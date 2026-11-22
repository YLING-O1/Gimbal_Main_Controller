/**
 * @file app_IMU.h
 * @brief BMI088 电阻加热温控的前台调用接口。
 * @author YLING
 * @date 2026/11/15
 *
 * 在 CubeMX 初始化 GPIO、SPI1、HRTIM1 后先初始化，再从同一前台任务反复调用更新函数。
 * 目标温度单位为 ℃，故障或停止时关闭加热。
 *
 * 三轴角速度的静止均值:X −0.002448; Y −0.001605; Z +0.001793
 * 
 *
 */

#ifndef GIMBAL_MAIN_CONTROLLER_APP_IMU_H
#define GIMBAL_MAIN_CONTROLLER_APP_IMU_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化传感器及 PWM 并设置目标温度，例 40.0f。首次测温前保持关闭。 */
bool App_IMU_Init(float kp, float ki, float kd, float target_c);

/** @brief 在主循环中频繁调用，内部按 1.5 s 节拍测温；未运行或本次控制失败返回 false。 */
bool App_IMU_Update(void);

/** @brief 停止恒温并关闭输出；再次调用 App_IMU_Init() 后可恢复。 */
void App_IMU_Stop(void);

#ifdef __cplusplus
}
#endif

#endif
