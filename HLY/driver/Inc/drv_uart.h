/**
 * @file drv_uart.h
 * @brief 声明串口循环 DMA 接收管理对象和轮询接口。
 * @author YLING
 * @date 2026/12/20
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

/**
 * @brief 串口循环 DMA 接收缓冲区。
 *
 * DMA 持续写入设备提供的数组，驱动维护读下标。调用方应在未读数据被覆盖前完成轮询。
 */
typedef struct
{
    volatile uint8_t *Rx_Data;  /**< 由设备提供、在接收期间保持有效的 DMA 写入区。 */
    uint16_t Size;              /**< 环形接收缓冲区容量（字节），至少为 2。 */
    uint16_t Read_Index;        /**< 下一个待读字节的下标，到达数组末尾后回绕。 */
} Struct_UART_Rx_Buffer;

/**
 * @brief 串口接收字节回调函数类型。
 *
 * UART_Poll 在轮询任务中按接收顺序逐字节调用，回调内应避免递归轮询同一串口。
 */
typedef void (*UART_Call_Back)(uint8_t Data);

/**
 * @brief 单个硬件串口的接收管理对象。
 *
 * 初始化时绑定外设、缓冲区和处理函数，前台轮询时按接收顺序逐字节分发。
 */
typedef struct
{
    UART_HandleTypeDef *UART_Handler;  /**< 当前绑定的 UART 外设句柄。 */
    Struct_UART_Rx_Buffer Rx_Buffer;   /**< 循环 DMA 使用的缓冲区与软件读下标。 */
    UART_Call_Back Callback_Function;  /**< 每取出一个新字节时同步调用的处理函数。 */
} Struct_UART_Manage_Object;

/**
 * @brief 串口 DMA 接收轮询结果。
 *
 * 设备层应根据返回值判断字节流是否连续，重启或出错后丢弃尚未组装完成的协议帧。
 */
typedef enum
{
    UART_POLL_OK = 0,     /**< 轮询正常，包括本轮没有新字节的情况。 */
    UART_POLL_RESTARTED,  /**< 接收中止后已成功重新启动，读下标已复位。 */
    UART_POLL_ERROR       /**< 绑定或 DMA 计数异常，或接收恢复失败。 */
} Enum_UART_Poll_Status;

extern Struct_UART_Manage_Object UART1_Manage_Object;
extern Struct_UART_Manage_Object UART2_Manage_Object;
extern Struct_UART_Manage_Object UART3_Manage_Object;
extern Struct_UART_Manage_Object UART4_Manage_Object;
extern Struct_UART_Manage_Object UART5_Manage_Object;

/**
 * @brief 绑定串口接收缓冲区和字节回调并启动循环 DMA。
 *
 * 缓冲区须长期有效且至少有两个字节。校验 DMA 配置和串口状态后启动接收，启动失败时撤销绑定。
 *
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
 * @brief 轮询串口循环 DMA 并逐字节分发新增数据。
 *
 * 本轮只处理读取 DMA 写入位置时已到达的字节，须在缓冲区被整圈覆盖前轮询。
 * 接收中止且串口就绪时尝试重启，成功后返回 UART_POLL_RESTARTED。
 *
 * @note 读写下标相等时无法识别整圈覆盖。
 * @return 轮询状态。返回值非 UART_POLL_OK 时，设备层应丢弃未完成的帧。
 */
Enum_UART_Poll_Status UART_Poll(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif
#endif /* GIMBAL_MAIN_CONTROLLER_DRV_UART_H */
