/**
 * @file drv_uart.c
 * @brief 管理串口循环 DMA 接收，在主循环中分发新增字节。
 * @author YLING
 * @date 2026/12/20
 *
 * 每轮只读取一次 DMA 写入位置，接收重启后从缓冲区起点读取。
 * 驱动不依赖设备协议，也不定义全局 UART 中断回调。
 */

#include "drv_uart.h"

Struct_UART_Manage_Object UART1_Manage_Object = {0};
Struct_UART_Manage_Object UART2_Manage_Object = {0};
Struct_UART_Manage_Object UART3_Manage_Object = {0};
Struct_UART_Manage_Object UART4_Manage_Object = {0};
Struct_UART_Manage_Object UART5_Manage_Object = {0};

/**
 * @brief 查找串口实例对应的管理对象。
 *
 * 按外设地址匹配 USART1 至 USART3、UART4 或 UART5，句柄为空或实例不匹配时返回空指针。
 */
static Struct_UART_Manage_Object *UART_Get_Object(UART_HandleTypeDef *huart)
{
    if (huart == NULL) return NULL;
    if (huart->Instance == USART1) return &UART1_Manage_Object;
    if (huart->Instance == USART2) return &UART2_Manage_Object;
    if (huart->Instance == USART3) return &UART3_Manage_Object;
    if (huart->Instance == UART4)  return &UART4_Manage_Object;
    if (huart->Instance == UART5)  return &UART5_Manage_Object;
    return NULL;
}

/**
 * @brief 从缓冲区起点启动串口 DMA 接收。
 *
 * 将读下标归零并清除串口接收错误标志，首次接收与中止后重启共用此入口。
 */
static HAL_StatusTypeDef UART_Start_Rx(Struct_UART_Manage_Object *obj)
{
    UART_HandleTypeDef *huart = obj->UART_Handler;
    Struct_UART_Rx_Buffer *buf = &obj->Rx_Buffer;

    buf->Read_Index = 0U;
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF |
                                 UART_CLEAR_PEF | UART_CLEAR_FEF);
    return HAL_UART_Receive_DMA(huart, (uint8_t *)buf->Rx_Data, buf->Size);
}

/**
 * @brief 绑定串口接收缓冲区和字节回调并启动循环 DMA。
 *
 * 缓冲区须长期有效且至少有两个字节。校验 DMA 配置和串口状态后启动接收，启动失败时撤销绑定。
 */
HAL_StatusTypeDef UART_Init(UART_HandleTypeDef *huart,
                            volatile uint8_t *Rx_Data, uint16_t Size,
                            UART_Call_Back Callback_Function)
{
    Struct_UART_Manage_Object *obj = UART_Get_Object(huart);
    if (obj == NULL || Rx_Data == NULL || Size < 2U || Callback_Function == NULL)
    {
        return HAL_ERROR;
    }

    DMA_HandleTypeDef *dma = huart->hdmarx;
    if (dma == NULL || dma->Init.Mode != DMA_CIRCULAR ||
        dma->Init.Direction != DMA_PERIPH_TO_MEMORY ||
        dma->Init.PeriphInc != DMA_PINC_DISABLE ||
        dma->Init.MemInc != DMA_MINC_ENABLE ||
        dma->Init.PeriphDataAlignment != DMA_PDATAALIGN_BYTE ||
        dma->Init.MemDataAlignment != DMA_MDATAALIGN_BYTE)
    {
        return HAL_ERROR;
    }

    if (obj->UART_Handler != NULL || huart->RxState != HAL_UART_STATE_READY)
    {
        return HAL_BUSY;
    }

    obj->UART_Handler = huart;
    obj->Rx_Buffer.Rx_Data = Rx_Data;
    obj->Rx_Buffer.Size = Size;
    obj->Callback_Function = Callback_Function;

    HAL_StatusTypeDef status = UART_Start_Rx(obj);
    if (status != HAL_OK)
    {
        /* 启动失败时撤销绑定，允许调用方重试。 */
        *obj = (Struct_UART_Manage_Object){0};
    }
    return status;
}

/**
 * @brief 轮询串口循环 DMA 并逐字节分发新增数据。
 *
 * 本轮只处理读取 DMA 写入位置时已到达的字节，须在缓冲区被整圈覆盖前轮询。
 * 接收中止且串口就绪时尝试重启，成功后返回 UART_POLL_RESTARTED。
 */
Enum_UART_Poll_Status UART_Poll(UART_HandleTypeDef *huart)
{
    Struct_UART_Manage_Object *obj = UART_Get_Object(huart);
    if (obj == NULL || obj->UART_Handler != huart || huart->hdmarx == NULL)
    {
        return UART_POLL_ERROR;
    }

    if (huart->RxState != HAL_UART_STATE_BUSY_RX)
    {
        if (huart->RxState != HAL_UART_STATE_READY ||
            HAL_UART_AbortReceive(huart) != HAL_OK ||
            UART_Start_Rx(obj) != HAL_OK)
        {
            return UART_POLL_ERROR;
        }
        return UART_POLL_RESTARTED;
    }

    Struct_UART_Rx_Buffer *buf = &obj->Rx_Buffer;
    const uint16_t left = (uint16_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
    if (left > buf->Size) return UART_POLL_ERROR;

    /* 写位置固定到本轮开始时，后来收到的字节留到下一轮。 */
    const uint16_t end = (left == 0U) ? 0U : (uint16_t)(buf->Size - left);
    while (buf->Read_Index != end)
    {
        uint8_t data = buf->Rx_Data[buf->Read_Index];
        buf->Read_Index++;
        if (buf->Read_Index == buf->Size)
        {
            buf->Read_Index = 0U;
        }
        obj->Callback_Function(data);
    }
    return UART_POLL_OK;
}
