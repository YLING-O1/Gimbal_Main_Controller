/**
 * @file drv_spi.h
 * @brief 带低有效软件片选的阻塞 SPI 事务接口。
 * @author YLING
 * @date 2026/11/13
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

typedef struct {
    SPI_HandleTypeDef *bus;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
} Drv_SPI_Device;

/** @brief length 单位为字节，timeout_ms 为本次 HAL 传输的有限毫秒预算。 */
HAL_StatusTypeDef Drv_SPI_Transfer(const Drv_SPI_Device *device,
                                   const uint8_t *tx, uint8_t *rx,
                                   uint16_t length, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif
