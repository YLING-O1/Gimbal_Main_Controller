/**
 * @file drv_spi.c
 * @brief 管理一次 SPI 全双工交换的片选和超时
 * @author YLING
 * @date 2026/12/20
 *
 * 仅在总线就绪后选中器件，传输退出时立即释放片选
 * 调用方须串行使用同一 SPI 总线，并允许 SysTick 运行
 */

#include "drv_spi.h"

/**
 * @brief 在软件片选控制下执行一次阻塞式 SPI 收发
 *
 * 在允许系统节拍运行的前台调用，length 以字节计，timeout_ms 为有限正值
 * 8 位总线就绪后拉低片选，传输结束或超时后释放片选并返回 HAL 状态
 */
HAL_StatusTypeDef Drv_SPI_Transfer(const Struct_SPI_Device *device,
                                   const uint8_t *tx, uint8_t *rx,
                                   uint16_t length, uint32_t timeout_ms)
{
    if (device == NULL || device->SPI_Handler == NULL || device->cs_port == NULL ||
        device->cs_pin == 0U || tx == NULL || rx == NULL || length == 0U ||
        timeout_ms == 0U || timeout_ms == HAL_MAX_DELAY ||
        __get_IPSR() != 0U || __get_PRIMASK() != 0U)
    {
        return HAL_ERROR;
    }
    if (HAL_SPI_GetState(device->SPI_Handler) != HAL_SPI_STATE_READY)
    {
        return HAL_BUSY;
    }
    if (device->SPI_Handler->Init.DataSize != SPI_DATASIZE_8BIT)
    {
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(device->cs_port, device->cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(device->SPI_Handler, tx, rx, length, timeout_ms);
    HAL_GPIO_WritePin(device->cs_port, device->cs_pin, GPIO_PIN_SET);
    return status;
}
