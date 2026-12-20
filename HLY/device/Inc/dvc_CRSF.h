/**
 * @file dvc_CRSF.h
 * @brief ELRS 接收机的 CRSF 通道、链路状态与失控检测接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 通过 drv_uart 轮询串口循环 DMA，校验帧并解析 16 路遥控通道（0x16）和链路状态（0x14）。
 * 在 CubeMX 中将串口配置为 420000 8N1，关闭 Overrun，开启循环模式 RX DMA。
 */

#ifndef DVC_CRSF_H
#define DVC_CRSF_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================ 参数配置 ============================ */

#define CRSF_BAUDRATE           420000U   /* ELRS 默认 CRSF 波特率 */
#define CRSF_FAILSAFE_MS        500U      /* 超过此时间未收到通道帧则判定失控 (ms) */
#define CRSF_DMA_BUF_SIZE       512U      /* DMA 环形接收缓冲区大小 (字节) */

/* ============================ 协议常量 ============================ */

#define CRSF_NUM_CHANNELS       16U       /* CRSF 通道总数 (CH1~CH16) */
#define CRSF_CH_MIN             172U      /* 通道原始最小值，约对应 988 us */
#define CRSF_CH_MID             992U      /* 通道原始中位值，对应 1500 us */
#define CRSF_CH_MAX             1811U     /* 通道原始最大值，约对应 2012 us */

/* ============================ 数据结构 ============================ */

/**
 * @brief CRSF 链路状态帧 0x14 的解析结果。
 *
 * 按协议分别保存上下行链路指标。RSSI 字段保存负 dBm 数值的绝对值，数值越小表示信号越强。
 */
typedef struct {
    uint8_t uplink_rssi_ant1;   /**< 天线 1 的上行接收信号强度（−dBm）。 */
    uint8_t uplink_rssi_ant2;   /**< 天线 2 的上行接收信号强度（−dBm）。 */
    uint8_t uplink_lq;          /**< 上行链路质量百分比，范围为 0 至 100。 */
    int8_t  uplink_snr;         /**< 上行信噪比（dB）。 */
    uint8_t active_antenna;     /**< 当前接收天线的索引。 */
    uint8_t rf_mode;            /**< 当前射频包速率档位。 */
    uint8_t uplink_tx_power;    /**< 上行发射功率档位编码。 */
    uint8_t downlink_rssi;      /**< 下行接收信号强度（−dBm）。 */
    uint8_t downlink_lq;        /**< 下行链路质量百分比。 */
    int8_t  downlink_snr;       /**< 下行信噪比（dB）。 */
} crsf_link_stats_t;

/**
 * @brief CRSF 接收机的通道、链路与接收统计。
 *
 * 通道帧和链路帧各自维护接收时刻。失控判断依据是否收到过有效通道帧及最近一次接收时间。
 */
typedef struct {
    uint16_t          ch[CRSF_NUM_CHANNELS];  /**< 原始 11 位通道值，通常为 172 至 1811，下标 0 至 15 对应 CH1 至 CH16。 */
    crsf_link_stats_t link;                   /**< 最近一次有效链路状态帧的解析结果。 */
    uint32_t          last_rc_tick;           /**< 最近一次收到有效遥控通道帧的系统时间（ms）。 */
    uint32_t          last_link_tick;         /**< 最近一次收到有效链路状态帧的系统时间（ms）。 */
    bool              rc_received;            /**< 初始化后是否至少收到过一帧有效遥控通道数据。 */
    uint32_t          rx_bytes;               /**< 串口回调交给协议解析器的累计字节数。 */
    uint8_t           last_rx_byte;           /**< 串口回调最近一次交付的原始字节。 */
    uint32_t          frames_ok;              /**< 通过 CRC 校验的累计帧数。 */
    uint32_t          frames_crc_err;         /**< 未通过 CRC 校验的累计帧数。 */
    uint32_t          uart_restarts;          /**< 串口接收中止后成功重启 DMA 的累计次数。 */
} crsf_state_t;

extern crsf_state_t crsf;

/* ============================ 接口函数 ============================ */

/**
 * @brief 绑定 CRSF 串口并启动循环 DMA 接收。
 *
 * 接收启动成功后清空解析状态并保存串口句柄，重复绑定时返回 HAL_BUSY。
 *
 * @param[in] huart 已完成外设与 Circular 模式 RX DMA 初始化的 UART 句柄指针。
 * @return 成功返回 HAL_OK，重复绑定返回 HAL_BUSY，配置无效或启动失败返回对应 HAL 错误。
 * @note 必须在对应的 MX_DMA_Init() 与 MX_USARTx_UART_Init() 之后调用。
 */
HAL_StatusTypeDef CRSF_Init(UART_HandleTypeDef *huart);

/**
 * @brief 在主循环中轮询并解析 CRSF 数据。
 *
 * 轮询出错或接收重启时丢弃未完成的帧，重启成功后累计恢复次数。
 *
 * @note 初始化成功后在主循环中频繁调用，须在 DMA 覆盖未读字节前处理数据。
 *       接收中止后由驱动尝试重启，丢弃未完成的帧以重新同步。
 */
void CRSF_Process(void);

/**
 * @brief 判断当前是否处于失控状态。
 *
 * 从未收到有效通道帧或距上次接收超过 CRSF_FAILSAFE_MS 时返回真，链路统计帧不刷新此计时。
 *
 * @return 上电后尚未收到通道帧，或距上次有效通道帧超过 CRSF_FAILSAFE_MS 时返回 true；否则返回 false。
 */
bool CRSF_IsFailsafe(void);

/**
 * @brief 查询并清除遥控通道的新帧标志。
 *
 * 返回自上次查询后是否收到有效通道帧，一次读取即清除标志，多帧到达只报告一次。
 *
 * @return 收到新通道帧返回 true，否则返回 false。
 */
bool CRSF_HasNewData(void);

/**
 * @brief 读取指定通道的原始 11 位数值。
 *
 * 通道下标从零开始，超出通道范围时返回中位值 CRSF_CH_MID。
 *
 * @param[in] ch 通道索引，范围 0~15（0 对应 CH1，15 对应 CH16）。
 * @return 通道原始值（约 172~1811）；若 ch 越界则返回中位值 CRSF_CH_MID (992)。
 */
uint16_t CRSF_GetRaw(uint8_t ch);

/**
 * @brief 将 CRSF 通道原始值换算为脉宽（µs）。
 *
 * 以中位值对应 1500 µs，按每计数 5/8 µs 换算并限制在 1000 至 2000 µs。
 *
 * @param[in] raw CRSF 原始通道值（约 172~1811，中位 992）。
 * @return 限幅后的 PWM 脉宽，范围 1000~2000 us，中位对应 1500 us。
 */
uint16_t CRSF_ToUs(uint16_t raw);

/**
 * @brief 读取通道对应的脉宽（µs）。
 *
 * 按从零开始的下标读取原始值再换算，越界通道返回中位脉宽 1500 µs。
 *
 * @param[in] ch 通道索引，范围 0~15（0 对应 CH1，15 对应 CH16）。
 * @return 限幅后的 PWM 脉宽，范围 1000~2000 us；ch 越界时返回 1500 us。
 */
uint16_t CRSF_GetUs(uint8_t ch);

/**
 * @brief 读取归一化的摇杆值。
 *
 * 以通道中位为零点，偏移量按 820 个计数对应 1000 缩放，并限制在正负 1000 以内。
 *
 * @param[in] ch 通道索引，范围 0~15（0 对应 CH1，15 对应 CH16）。
 * @return 限幅后的有符号归一化值，范围 -1000~1000，中位为 0；ch 越界时返回 0。
 */
int16_t CRSF_GetNorm(uint8_t ch);

/**
 * @brief 读取指定开关通道对应的离散档位编号。
 *
 * 将脉宽区间等分为指定档数，编号从零开始。档数小于 2 时返回零。
 *
 * @param[in] ch 通道索引，范围 0~15（0 对应 CH1，15 对应 CH16）。
 * @param[in] positions 开关总档位数（例如两段开关传 2，三段开关传 3）。
 * @return 当前档位索引，范围 0 ~ (positions - 1)；当 positions < 2 时固定返回 0。
 * @note ELRS 协议中 CH5（索引 4）通常为 1-bit 两段通道，三段开关建议配置在 CH6 及以后。
 */
uint8_t CRSF_GetSwitch(uint8_t ch, uint8_t positions);

#ifdef __cplusplus
}
#endif

#endif /* DVC_CRSF_H */
