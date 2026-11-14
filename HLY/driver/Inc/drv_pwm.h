/**
 * @file drv_pwm.h
 * @brief 板载 HRTIM1 Timer C 单路 PWM 输出接口。
 * @author YLING
 * @date 2026/11/13
 *
 * 由单个前台任务在 MX_HRTIM1_Init() 后调用，占空比以千分比表示。
 * TC1 从 PB12 输出，频率沿用 CubeMX 配置。
 */

#ifndef GIMBAL_MAIN_CONTROLLER_DRV_PWM_H
#define GIMBAL_MAIN_CONTROLLER_DRV_PWM_H

#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 启动计数器，保持 TC1 关闭；重复初始化也会先关闭输出。 */
HAL_StatusTypeDef Drv_PWM_Init(void);

/** @brief 0 为立即关闭，1～1000 为输出占空比；超范围时关闭并返回错误。 */
HAL_StatusTypeDef Drv_PWM_SetDuty(uint16_t duty_permille);

/** @brief 立即禁止 TC1 输出，可重复调用，不停止 Timer C 计数。 */
void Drv_PWM_Stop(void);

#ifdef __cplusplus
}
#endif

#endif
