/**
 * @file app_IMU.h
 * @brief BMI088 温控、六轴采样和云台姿态更新接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 完成 GPIO、SPI1 和 HRTIM1 初始化后，在同一前台任务中调用温控和采样接口。目标温度使用 ℃。
 * 陀螺仪三轴静止均值（rad/s）分别为 X −0.002448、Y −0.001605、Z +0.001793。
 */

#ifndef GIMBAL_MAIN_CONTROLLER_APP_IMU_H
#define GIMBAL_MAIN_CONTROLLER_APP_IMU_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_rotation_matrix.h"
#include "dvc_BMI088.h"

#ifdef __cplusplus
extern "C" {
#endif

extern Struct_BMI088_Data Gimbal_BMI088_Data;
extern bool gimbal_attitude_ready;

extern bool imu_ready;     /* BMI088 是否初始化成功 */
extern bool heater_running;
extern uint32_t last_read_ms; /* 上次读取时间，单位 ms */
extern Enum_BMI088_Status imu_read_status;

/**
 * @brief 初始化 BMI088 温控并复位姿态解算状态。
 *
 * 在 GPIO、SPI1 和 HRTIM1 就绪后从前台调用。记录温控初始化结果，重置四元数、积分反馈和偏航圈数。
 */
void App_IMU_Init(float kp, float ki, float kd, float target_c);

/**
 * @brief 在前台更新 BMI088 温控。
 *
 * 由设备层按 1.5 s 采样周期调节占空比，未运行或本次调节失败时返回 false。
 */
bool App_IMU_Update(void);

/**
 * @brief 停止 BMI088 恒温控制。
 *
 * 关闭加热输出并复位温控 PID，恢复加热需重新初始化。
 */
void App_IMU_Stop(void);

/**
 * @brief 在前台维护温控并读取 BMI088 数据以更新姿态。
 *
 * 绑定云台 IMU 后反复调用，采样间隔至少为 2 ms。读取成功后扣除陀螺仪零偏，再解算姿态。
 * 温控更新失败时停止加热，传感器读取状态由 imu_read_status 记录。
 */
void App_IMU_Data_Processing(void);

#ifdef __cplusplus
}
#endif

#endif
