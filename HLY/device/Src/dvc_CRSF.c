/**
 * @file dvc_CRSF.c
 * @brief ELRS 接收机（CRSF 协议）字节流解析与通道换算实现。
 * @author YLING
 * @date 2026/12/13
 *
 * 通过查询 HAL RX DMA 剩余计数推进读指针，在主循环上下文完成 CRSF 帧同步、CRC8 校验、
 * 16×11 位通道解包与链路状态提取，无需占用全局 UART 回调。
 *
 * CRSF 帧格式：
 *   [ADDR] [LEN] [TYPE] [PAYLOAD ...] [CRC8]
 *   - LEN  = TYPE + PAYLOAD + CRC8 的字节数
 *   - CRC8 = 多项式 0xD5，覆盖范围 TYPE + PAYLOAD
 */

#include "dvc_CRSF.h"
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
static uint16_t            rd_idx = 0;                  /* 环形缓冲读指针 */
static uint8_t             frame[CRSF_FRAME_MAX];       /* 当前正在拼装的 CRSF 帧 */
static uint8_t             frame_pos = 0;               /* 当前帧已接收字节数 */
static volatile bool       new_data = false;            /* 新通道帧到达标志 */

/* ============================ 内部函数 ============================ */

/**
 * @brief 计算 CRSF 协议使用的 CRC8 校验值（多项式 0xD5，初值 0x00）。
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
 * @brief 将 22 字节紧凑负载按小端位序解包为 16 个 11 位通道值，写入 crsf.ch[]。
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
 * @brief 向 CRSF 帧解析状态机喂入单个字节，收满整帧后校验并分发。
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
 * @brief 重置解析位置、清除串口错误标志并启动 DMA 循环接收。
 */
static void crsf_start_rx(void)
{
    rd_idx    = 0;
    frame_pos = 0;
    __HAL_UART_CLEAR_FLAG(crsf_huart, UART_CLEAR_OREF | UART_CLEAR_NEF |
                                      UART_CLEAR_PEF  | UART_CLEAR_FEF);
    (void)HAL_UART_Receive_DMA(crsf_huart, (uint8_t *)dma_buf, CRSF_DMA_BUF_SIZE);
}

/* ============================ 接口函数 ============================ */

/**
 * @brief 初始化 CRSF 驱动状态并启动指定串口的 DMA 循环接收。
 *
 * @param[in] huart 已配置完成的 HAL UART 句柄指针（必须关联 Circular 模式 RX DMA）。
 * @return 成功返回 HAL_OK；huart 或其 hdmarx 为 NULL 时返回 HAL_ERROR。
 */
HAL_StatusTypeDef CRSF_Init(UART_HandleTypeDef *huart)
{
    if (huart == NULL || huart->hdmarx == NULL) return HAL_ERROR; /* 必须配置 RX DMA */
    memset(&crsf, 0, sizeof(crsf));
    crsf_huart = huart;
    crsf_start_rx();
    return HAL_OK;
}

/**
 * @brief 轮询串口接收状态与 DMA 写指针，将缓冲区中的新字节送入解析状态机。
 *
 * @note 需在主循环中周期调用；若串口因错误中断退出接收状态，本函数会自动重启 DMA。
 */
void CRSF_Process(void)
{
    if (crsf_huart == NULL) return;

    /* 串口出错导致 DMA 接收被 HAL 中止时，自动重启 */
    if (crsf_huart->RxState != HAL_UART_STATE_BUSY_RX) {
        (void)HAL_UART_AbortReceive(crsf_huart);
        crsf.uart_restarts++;
        crsf_start_rx();
        return;
    }

    uint16_t wr_idx = (uint16_t)(CRSF_DMA_BUF_SIZE -
                                 __HAL_DMA_GET_COUNTER(crsf_huart->hdmarx));
    if (wr_idx >= CRSF_DMA_BUF_SIZE) wr_idx = 0;

    while (rd_idx != wr_idx) {
        uint8_t b = dma_buf[rd_idx];
        crsf.rx_bytes++;
        crsf.last_rx_byte = b;
        crsf_parse_byte(b);
        rd_idx = (uint16_t)((rd_idx + 1U) % CRSF_DMA_BUF_SIZE);
    }
}

/**
 * @brief 判断当前是否处于失控状态。
 *
 * @return 未收到过通道帧或超时未更新（超过 CRSF_FAILSAFE_MS）返回 true，否则返回 false。
 */
bool CRSF_IsFailsafe(void)
{
    if (!crsf.rc_received) return true;
    return (HAL_GetTick() - crsf.last_rc_tick) > CRSF_FAILSAFE_MS;
}

/**
 * @brief 检查并清除新 RC 通道帧到达标志。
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
 * @param[in] ch 通道索引（0~15 对应 CH1~CH16）。
 * @return 通道原始值（约 172~1811）；越界时返回中位值 CRSF_CH_MID。
 */
uint16_t CRSF_GetRaw(uint8_t ch)
{
    if (ch >= CRSF_NUM_CHANNELS) return CRSF_CH_MID;
    return crsf.ch[ch];
}

/**
 * @brief 将 CRSF 原始 11 位通道值线性转换为 1000~2000 us 标准脉宽。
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
 * @brief 读取指定通道并转换为 1000~2000 us 标准脉宽。
 *
 * @param[in] ch 通道索引（0~15 对应 CH1~CH16）。
 * @return 限幅后的 PWM 脉宽（1000~2000 us）；越界时返回 1500 us。
 */
uint16_t CRSF_GetUs(uint8_t ch)
{
    return CRSF_ToUs(CRSF_GetRaw(ch));
}

/**
 * @brief 读取指定通道并归一化到 -1000~1000。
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
