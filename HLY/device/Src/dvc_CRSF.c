/**
 * @file dvc_CRSF.c
 * @brief ELRS 接收机的 CRSF 字节流解析与通道换算实现。
 * @author YLING
 * @date 2026/12/20
 *
 * 通过 drv_uart 轮询循环 DMA，在主循环逐字节组帧并解析通道和链路状态，接收重启时重新同步。
 * 帧格式为 [ADDR] [LEN] [TYPE] [PAYLOAD ...] [CRC8]。LEN 从 TYPE 计至 CRC8，校验覆盖类型和负载，多项式为 0xD5。
 */

#include "dvc_CRSF.h"
#include "drv_uart.h"
#include <string.h>

/* ---------------------------- 协议定义 ---------------------------- */
#define CRSF_ADDR_FLIGHT_CTRL       0xC8U   /* 目标地址：飞控 / 主控 */
#define CRSF_ADDR_TRANSMITTER       0xEEU   /* 目标地址：发射机 / 广播同步字节 */
#define CRSF_FRAME_MAX              64U     /* CRSF 单帧最大总长度 (字节) */
#define CRSF_TYPE_LINK_STATS        0x14U   /* 帧类型：链路状态 */
#define CRSF_TYPE_RC_CHANNELS       0x16U   /* 帧类型：16 通道 RC 数据 */
#define CRSF_RC_PAYLOAD_LEN         22U     /* RC 通道负载长度 (16 * 11 bit = 22 B) */
#define CRSF_LINK_PAYLOAD_LEN       10U     /* 链路状态负载长度 (10 B) */

/* ---------------------------- 静态变量 ---------------------------- */
crsf_state_t crsf;

static UART_HandleTypeDef *crsf_huart = NULL;           /* 绑定的串口句柄 */
static volatile uint8_t    dma_buf[CRSF_DMA_BUF_SIZE];  /* DMA 环形接收缓冲区 */
static uint8_t             frame[CRSF_FRAME_MAX];       /* 当前正在拼装的 CRSF 帧 */
static uint8_t             frame_pos = 0;               /* 当前帧已接收字节数 */
static volatile bool       new_data = false;            /* 新通道帧到达标志 */

/* ============================ 内部函数 ============================ */

/**
 * @brief 计算 CRSF 帧的 CRC8 校验值。
 *
 * 初值为 0，多项式为 0xD5。组帧时从类型字节开始计算，覆盖整个负载。
 *
 * @param[in] data 待校验数据起始地址（通常为帧内 TYPE 字段位置）。
 * @param[in] len 待校验字节数（TYPE 与 PAYLOAD 长度之和）。
 * @return 计算得到的 8 位 CRC 校验值。
 */
static uint8_t crsf_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0xD5U) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/**
 * @brief 解包 CRSF 遥控通道数据。
 *
 * 从 22 字节负载的低位开始依次取出 16 个 11 位通道值，按通道顺序写入 crsf.ch。
 *
 * @param[in] p 指向 RC 通道帧负载起始位置的指针，长度至少为 22 字节。
 */
static void crsf_unpack_channels(const uint8_t *p)
{
    uint32_t bits  = 0;
    uint8_t  nbits = 0;
    uint8_t  idx   = 0;

    for (uint8_t i = 0; i < CRSF_RC_PAYLOAD_LEN && idx < CRSF_NUM_CHANNELS; i++) {
        bits  |= (uint32_t)p[i] << nbits;
        nbits += 8;
        while (nbits >= 11 && idx < CRSF_NUM_CHANNELS) {
            crsf.ch[idx++] = (uint16_t)(bits & 0x7FFU);
            bits  >>= 11;
            nbits  -= 11;
        }
    }
}

/**
 * @brief 根据帧类型分发并处理已通过 CRC 校验的完整 CRSF 帧。
 *
 * 通道帧更新遥控数据、时间戳和新帧标志，链路帧单独更新通信统计。
 *
 * @note 仅处理 RC 通道帧（0x16）与链路状态帧（0x14），其他帧类型直接忽略。
 */
static void crsf_handle_frame(void)
{
    const uint8_t  len     = frame[1];
    const uint8_t  type    = frame[2];
    const uint8_t *payload = &frame[3];
    const uint8_t  plen    = (uint8_t)(len - 2U);   /* 去掉 TYPE 和 CRC */

    switch (type) {
    case CRSF_TYPE_RC_CHANNELS:
        if (plen == CRSF_RC_PAYLOAD_LEN) {
            crsf_unpack_channels(payload);
            crsf.last_rc_tick = HAL_GetTick();
            crsf.rc_received  = true;
            new_data          = true;
        }
        break;

    case CRSF_TYPE_LINK_STATS:
        if (plen >= CRSF_LINK_PAYLOAD_LEN) {
            crsf.link.uplink_rssi_ant1 = payload[0];
            crsf.link.uplink_rssi_ant2 = payload[1];
            crsf.link.uplink_lq        = payload[2];
            crsf.link.uplink_snr       = (int8_t)payload[3];
            crsf.link.active_antenna   = payload[4];
            crsf.link.rf_mode          = payload[5];
            crsf.link.uplink_tx_power  = payload[6];
            crsf.link.downlink_rssi    = payload[7];
            crsf.link.downlink_lq      = payload[8];
            crsf.link.downlink_snr     = (int8_t)payload[9];
            crsf.last_link_tick        = HAL_GetTick();
        }
        break;

    default:
        break;  /* 其他帧类型忽略 */
    }
}

/**
 * @brief 将一个接收字节送入 CRSF 组帧状态机。
 *
 * 识别地址并检查长度，收齐一帧后核对 CRC。仅校验通过的帧进入分发流程。
 *
 * @param[in] b 从 DMA 环形缓冲区读取到的单个字节。
 */
static void crsf_parse_byte(uint8_t b)
{
    if (frame_pos == 0U) {
        /* 等待帧头同步字节 */
        if (b != CRSF_ADDR_FLIGHT_CTRL && b != CRSF_ADDR_TRANSMITTER) return;
    } else if (frame_pos == 1U) {
        /* 长度字段合法性检查 */
        if (b < 2U || b > (CRSF_FRAME_MAX - 2U)) {
            if (b == CRSF_ADDR_FLIGHT_CTRL || b == CRSF_ADDR_TRANSMITTER) {
                frame[0] = b;
                frame_pos = 1U;
            } else {
                frame_pos = 0U;
            }
            return;
        }
    }

    frame[frame_pos++] = b;

    if (frame_pos >= 2U && frame_pos == (uint8_t)(frame[1] + 2U)) {
        const uint8_t len = frame[1];
        if (crsf_crc8(&frame[2], (uint8_t)(len - 1U)) == frame[len + 1U]) {
            crsf.frames_ok++;
            crsf_handle_frame();
        } else {
            crsf.frames_crc_err++;
        }
        frame_pos = 0;
    }
}

/**
 * @brief 接收串口轮询分发的 CRSF 字节。
 *
 * 累计接收字节数并保存最新字节，再按接收顺序交给组帧状态机。
 */
static void CRSF_RxByte(uint8_t b)
{
    crsf.rx_bytes++;
    crsf.last_rx_byte = b;
    crsf_parse_byte(b);
}

/* ============================ 接口函数 ============================ */

/**
 * @brief 绑定 CRSF 串口并启动循环 DMA 接收。
 *
 * 接收启动成功后清空解析状态并保存串口句柄，重复绑定时返回 HAL_BUSY。
 */
HAL_StatusTypeDef CRSF_Init(UART_HandleTypeDef *huart)
{
    if (crsf_huart != NULL) return HAL_BUSY;

    HAL_StatusTypeDef status = UART_Init(huart, dma_buf, CRSF_DMA_BUF_SIZE, CRSF_RxByte);
    if (status != HAL_OK) return status;

    memset(&crsf, 0, sizeof(crsf));
    frame_pos = 0U;
    new_data = false;
    crsf_huart = huart;
    return HAL_OK;
}

/**
 * @brief 在主循环中轮询并解析 CRSF 数据。
 *
 * 轮询出错或接收重启时丢弃未完成的帧，重启成功后累计恢复次数。
 */
void CRSF_Process(void)
{
    if (crsf_huart == NULL) return;

    Enum_UART_Poll_Status status = UART_Poll(crsf_huart);
    if (status != UART_POLL_OK) frame_pos = 0U;
    if (status == UART_POLL_RESTARTED) crsf.uart_restarts++;
}

/**
 * @brief 判断当前是否处于失控状态。
 *
 * 从未收到有效通道帧或距上次接收超过 CRSF_FAILSAFE_MS 时返回真，链路统计帧不刷新此计时。
 *
 * @return 未收到过通道帧或超时未更新（超过 CRSF_FAILSAFE_MS）返回 true，否则返回 false。
 */
bool CRSF_IsFailsafe(void)
{
    if (!crsf.rc_received) return true;
    return (HAL_GetTick() - crsf.last_rc_tick) > CRSF_FAILSAFE_MS;
}

/**
 * @brief 查询并清除遥控通道的新帧标志。
 *
 * 返回自上次查询后是否收到有效通道帧，一次读取即清除标志，多帧到达只报告一次。
 *
 * @return 自上次调用后收到至少一帧有效通道数据返回 true，否则返回 false。
 */
bool CRSF_HasNewData(void)
{
    bool r   = new_data;
    new_data = false;
    return r;
}

/**
 * @brief 读取指定通道的原始 11 位数值。
 *
 * 通道下标从零开始，超出通道范围时返回中位值 CRSF_CH_MID。
 *
 * @param[in] ch 通道索引（0~15 对应 CH1~CH16）。
 * @return 通道原始值（约 172~1811）；越界时返回中位值 CRSF_CH_MID。
 */
uint16_t CRSF_GetRaw(uint8_t ch)
{
    if (ch >= CRSF_NUM_CHANNELS) return CRSF_CH_MID;
    return crsf.ch[ch];
}

/**
 * @brief 将 CRSF 通道原始值换算为脉宽（µs）。
 *
 * 以中位值对应 1500 µs，按每计数 5/8 µs 换算并限制在 1000 至 2000 µs。
 *
 * @param[in] raw CRSF 原始通道值（约 172~1811，中位 992）。
 * @return 限幅后的 PWM 脉宽（1000~2000 us）。
 */
uint16_t CRSF_ToUs(uint16_t raw)
{
    int32_t us = ((int32_t)raw - (int32_t)CRSF_CH_MID) * 5 / 8 + 1500;
    if (us < 1000) us = 1000;
    if (us > 2000) us = 2000;
    return (uint16_t)us;
}

/**
 * @brief 读取通道对应的脉宽（µs）。
 *
 * 按从零开始的下标读取原始值再换算，越界通道返回中位脉宽 1500 µs。
 *
 * @param[in] ch 通道索引（0~15 对应 CH1~CH16）。
 * @return 限幅后的 PWM 脉宽（1000~2000 us）；越界时返回 1500 us。
 */
uint16_t CRSF_GetUs(uint8_t ch)
{
    return CRSF_ToUs(CRSF_GetRaw(ch));
}

/**
 * @brief 读取归一化的摇杆值。
 *
 * 以通道中位为零点，偏移量按 820 个计数对应 1000 缩放，并限制在正负 1000 以内。
 *
 * @param[in] ch 通道索引（0~15 对应 CH1~CH16）。
 * @return 归一化摇杆值（-1000~1000，中位为 0）；越界时返回 0。
 */
int16_t CRSF_GetNorm(uint8_t ch)
{
    int32_t v = ((int32_t)CRSF_GetRaw(ch) - (int32_t)CRSF_CH_MID) * 1000 / 820;
    if (v < -1000) v = -1000;
    if (v >  1000) v =  1000;
    return (int16_t)v;
}

/**
 * @brief 读取指定开关通道对应的离散档位编号。
 *
 * 将脉宽区间等分为指定档数，编号从零开始。档数小于 2 时返回零。
 *
 * @param[in] ch 通道索引（0~15 对应 CH1~CH16）。
 * @param[in] positions 开关档位总数（如两段传 2，三段传 3）。
 * @return 档位编号 0 ~ (positions - 1)；positions < 2 时返回 0。
 */
uint8_t CRSF_GetSwitch(uint8_t ch, uint8_t positions)
{
    if (positions < 2U) return 0;
    uint32_t pos = ((uint32_t)CRSF_GetUs(ch) - 1000U) * positions / 1001U;
    if (pos >= positions) pos = positions - 1U;
    return (uint8_t)pos;
}
