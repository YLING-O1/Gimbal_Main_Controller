/**
 * @file dvc_CRSF.h
 * @brief ELRS 接收机（CRSF 协议）驱动接口。
 * @author YLING
 * @date 2026/12/13
 *
 * 基于 STM32G474 HAL 的 USART + DMA 循环接收模式，在主循环轮询解析 CRSF 数据帧。
 * 支持 16 通道 RC 遥控数据（0x16）与链路状态（0x14）解析、CRC8 校验、失控检测及串口错误自动恢复。
 * 使用前需在 CubeMX 中将对应串口配置为 420000 8N1、关闭 Overrun、开启 Circular 模式 RX DMA。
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
 * @brief CRSF 链路状态帧（0x14）解析结果。
 */
typedef struct {
    uint8_t uplink_rssi_ant1;   /* 上行 RSSI 天线 1 (-dBm，数值越小信号越好) */
    uint8_t uplink_rssi_ant2;   /* 上行 RSSI 天线 2 (-dBm) */
    uint8_t uplink_lq;          /* 上行链路质量 0~100 (%) */
    int8_t  uplink_snr;         /* 上行信噪比 (dB) */
    uint8_t active_antenna;     /* 当前使用的接收天线索引 */
    uint8_t rf_mode;            /* 射频包速率档位 */
    uint8_t uplink_tx_power;    /* 上行发射功率档位 */
    uint8_t downlink_rssi;      /* 下行 RSSI (-dBm) */
    uint8_t downlink_lq;        /* 下行链路质量 (%) */
    int8_t  downlink_snr;       /* 下行信噪比 (dB) */
} crsf_link_stats_t;

/**
 * @brief CRSF 接收机全局状态与通道数据结构体。
 */
typedef struct {
    uint16_t          ch[CRSF_NUM_CHANNELS]; /* 原始通道值 172~1811，下标 0~15 对应 CH1~CH16 */
    crsf_link_stats_t link;                  /* 最近一次收到的链路状态 */
    uint32_t          last_rc_tick;          /* 最近一次收到有效通道帧的系统时间 (ms) */
    uint32_t          last_link_tick;        /* 最近一次收到有效链路帧的系统时间 (ms) */
    bool              rc_received;           /* 上电后是否至少收到过一帧有效通道数据 */
    uint32_t          rx_bytes;              /* 串口 DMA 累计收到的原始字节数 */
    uint8_t           last_rx_byte;          /* 最近收到的原始字节值 */
    uint32_t          frames_ok;             /* CRC 校验通过的累计帧数 */
    uint32_t          frames_crc_err;        /* CRC 校验失败的累计帧数 */
    uint32_t          uart_restarts;         /* 串口异常后自动重启 DMA 接收的累计次数 */
} crsf_state_t;

extern crsf_state_t crsf;

/* ============================ 接口函数 ============================ */

/**
 * @brief 初始化 CRSF 驱动并启动指定串口的 DMA 循环接收。
 *
 * @param[in] huart 已完成外设与 Circular 模式 RX DMA 初始化的 UART 句柄指针。
 * @return 初始化并启动接收成功返回 HAL_OK；句柄或 RX DMA 未配置返回 HAL_ERROR。
 * @note 必须在对应的 MX_DMA_Init() 与 MX_USARTx_UART_Init() 之后调用。
 */
HAL_StatusTypeDef CRSF_Init(UART_HandleTypeDef *huart);

/**
 * @brief 轮询 DMA 环形缓冲区并解析新到达的 CRSF 字节流。
 *
 * @note 需在主循环中频繁调用（建议间隔不超过 10 ms），避免 512 字节缓冲溢出丢帧。
 *       若检测到串口因噪声/帧错误退出接收状态，本函数会自动中止并重启 DMA 接收。
 */
void CRSF_Process(void);

/**
 * @brief 判断接收机当前是否处于失控（Failsafe）状态。
 *
 * @return 上电后尚未收到通道帧，或距上次有效通道帧超过 CRSF_FAILSAFE_MS 时返回 true；否则返回 false。
 */
bool CRSF_IsFailsafe(void);

/**
 * @brief 查询自上次调用以来是否收到了新的 RC 通道帧。
 *
 * @return 收到新通道帧返回 true，否则返回 false。
 * @note 该标志在读取后会自动清零，适合按帧触发控制更新。
 */
bool CRSF_HasNewData(void);

/**
 * @brief 获取指定通道的 CRSF 原始 11 位数值。
 *
 * @param[in] ch 通道索引，范围 0~15（0 对应 CH1，15 对应 CH16）。
 * @return 通道原始值（约 172~1811）；若 ch 越界则返回中位值 CRSF_CH_MID (992)。
 */
uint16_t CRSF_GetRaw(uint8_t ch);

/**
 * @brief 将 CRSF 原始 11 位通道值线性换算为标准 PWM 脉宽（微秒）。
 *
 * @param[in] raw CRSF 原始通道值（约 172~1811，中位 992）。
 * @return 限幅后的 PWM 脉宽，范围 1000~2000 us，中位对应 1500 us。
 */
uint16_t CRSF_ToUs(uint16_t raw);

/**
 * @brief 获取指定通道对应的标准 PWM 脉宽值（微秒）。
 *
 * @param[in] ch 通道索引，范围 0~15（0 对应 CH1，15 对应 CH16）。
 * @return 限幅后的 PWM 脉宽，范围 1000~2000 us；ch 越界时返回 1500 us。
 */
uint16_t CRSF_GetUs(uint8_t ch);

/**
 * @brief 获取指定通道的归一化摇杆值。
 *
 * @param[in] ch 通道索引，范围 0~15（0 对应 CH1，15 对应 CH16）。
 * @return 限幅后的有符号归一化值，范围 -1000~1000，中位为 0；ch 越界时返回 0。
 */
int16_t CRSF_GetNorm(uint8_t ch);

/**
 * @brief 将指定开关通道映射为离散档位索引。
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
