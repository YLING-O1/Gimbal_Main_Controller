/**
 * @file app_IMU.c
 * @brief BMI088 加热电阻恒温控制的应用层入口。
 * @author YLING
 * @date 2026/11/20
 *
 * 三个接口共用设备层的温控状态，由同一前台任务初始化、更新和停止。
 * 目标温度单位为 ℃，占空比限制和故障关断由 dvc_BMI088 处理。
 */
#include "app_IMU.h"
#include "dvc_BMI088.h"

/**
 * @brief 初始化恒温控制。
 * @param[in] target_c 目标温度，单位 ℃。
 * @return 初始化成功返回 true，失败返回 false。
 */
bool App_IMU_Init(float kp, float ki, float kd, float target_c)
{
    return BMI088_Heater_Init(kp, ki, kd, target_c);
}

/**
 * @brief 在前台更新恒温控制。
 * @return 控制正常返回 true，未启动或本次更新失败返回 false。
 */
bool App_IMU_Update(void)
{
    return BMI088_Heater_Update();
}

/**
 * @brief 停止恒温控制并关闭加热电阻。
 */
void App_IMU_Stop(void)
{
    BMI088_Heater_Stop();
}
