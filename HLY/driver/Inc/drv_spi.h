/**
 * @file drv_spi.h
 * @brief 带低有效软件片选的阻塞 SPI 事务接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 在 GPIO、SPI 初始化后，由同一前台任务独占总线调用。
 * 每次事务同时发送和接收指定数量的 8 位数据。
 */

#ifndef GIMBAL_MAIN_CONTROLLER_DRV_SPI_H
#define GIMBAL_MAIN_CONTROLLER_DRV_SPI_H

#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 使用低有效软件片选的 SPI 设备。
 *
 * 同一总线上的设备通过独立片选区分，传输前拉低片选，传输结束后释放。
 */
typedef struct {
    SPI_HandleTypeDef *bus;  /**< 已配置为 8 位数据宽度的 SPI 总线句柄。 */
    GPIO_TypeDef *cs_port;   /**< 片选引脚所在的 GPIO 端口。 */
    uint16_t cs_pin;         /**< 片选引脚对应的 GPIO 位掩码。 */
} Drv_SPI_Device;

/**
 * @brief 在软件片选控制下执行一次阻塞式 SPI 收发。
 *
 * 在允许系统节拍运行的前台调用，length 以字节计，timeout_ms 为有限正值。
 * 8 位总线就绪后拉低片选，传输结束或超时后释放片选并返回 HAL 状态。
 */
HAL_StatusTypeDef Drv_SPI_Transfer(const Drv_SPI_Device *device,
                                   const uint8_t *tx, uint8_t *rx,
                                   uint16_t length, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif
