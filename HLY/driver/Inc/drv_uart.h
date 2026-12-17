/**
 * @file drv_uart.h
 * @brief 声明串口循环 DMA 接收管理对象和轮询接口。
 * @author YLING
 * @date 2026/12/14
 *
 * 设备提供长期有效的接收数组，容量单位为字节。
 * 每个串口由一个前台任务轮询，字节处理函数在该任务中执行。
 */

#ifndef GIMBAL_MAIN_CONTROLLER_DRV_UART_H
#define GIMBAL_MAIN_CONTROLLER_DRV_UART_H

#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief DMA 直接写入设备提供的数组，读指针由驱动独占。 */
typedef struct
{
    volatile uint8_t *Rx_Data;
    uint16_t Size;        /* 接收容量，单位为字节 */
    uint16_t Read_Index;  /* 下一个待处理字节的下标 */
} Struct_UART_Rx_Buffer;

/** @brief 由 UART_Poll 同步调用，禁止递归轮询同一串口。 */
typedef void (*UART_Call_Back)(uint8_t Data);

/** @brief 每个硬件串口独立的接收管理对象。 */
typedef struct
{
    UART_HandleTypeDef *UART_Handler;
    Struct_UART_Rx_Buffer Rx_Buffer;
    UART_Call_Back Callback_Function;
} Struct_UART_Manage_Object;

typedef enum
{
    UART_POLL_OK = 0,     /* 正常，包含没有新数据的情况 */
    UART_POLL_RESTARTED,  /* 接收已重新启动，丢弃未完成的帧 */
    UART_POLL_ERROR       /* 未绑定或接收恢复失败 */
} Enum_UART_Poll_Status;

extern Struct_UART_Manage_Object UART1_Manage_Object;
extern Struct_UART_Manage_Object UART2_Manage_Object;
extern Struct_UART_Manage_Object UART3_Manage_Object;
extern Struct_UART_Manage_Object UART4_Manage_Object;
extern Struct_UART_Manage_Object UART5_Manage_Object;

/**
 * @brief 在外设和 DMA 初始化后绑定一个字节处理函数并启动循环接收。
 * @param huart 已关联字节宽度、内存自增的循环 RX DMA 的串口。
 * @param Rx_Data 在整个接收期间保持有效的缓冲区。
 * @param Size 缓冲区容量，至少 2 字节。
 * @param Callback_Function 在轮询时按接收顺序调用的处理函数。
 * @return 成功返回 HAL_OK，重复绑定返回 HAL_BUSY，参数或配置无效返回 HAL_ERROR。
 */
HAL_StatusTypeDef UART_Init(UART_HandleTypeDef *huart,
                            volatile uint8_t *Rx_Data, uint16_t Size,
                            UART_Call_Back Callback_Function);

/**
 * @brief 只分发轮询开始时已写入的字节，必要时重新启动接收。
 * @note 须在 DMA 覆盖未读数据前完成处理。读写下标相等时无法识别整圈覆盖。
 * @return 轮询状态。返回值非 UART_POLL_OK 时，设备层应丢弃未完成的帧。
 */
Enum_UART_Poll_Status UART_Poll(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif
#endif /* GIMBAL_MAIN_CONTROLLER_DRV_UART_H */
