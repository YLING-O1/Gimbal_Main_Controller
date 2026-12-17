/**
 * @file app_motor.h
 * @brief 摩擦轮、拨弹盘与 RS05 云台电机的状态及应用控制接口。
 * @author YLING
 * @date 2026/11/15
 *
 * 声明电机对象、反馈变量，以及初始化、CAN 接收和目标设置接口。
 * RS05 云台对象包含角度与速度 PID，并提供在线检测和周期控制入口。
 */
#ifndef GIMBAL_G4_APP_MOTOR_H
#define GIMBAL_G4_APP_MOTOR_H

#include "drv_can.h"
#include "dvc_DJI_M3508.h"
#include "dvc_DJI_M2006.h"
#include "dvc_RobStride_RS05.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RS05_FEEDBACK_TIMEOUT_MS 100U

/* RS05 电流指令最终安全上限（单位 A，电机协议上限 ±16 A，建议按实车留余量） */
#define GIMBAL_YAW_MAX_CURRENT_A    10.0f
#define GIMBAL_PITCH_MAX_CURRENT_A  10.0f

extern Struct_RM_Motor_M3508 Friction_Wheel_Motor_Left;
extern Struct_RM_Motor_M3508 Friction_Wheel_Motor_Right;
extern Struct_RM_Motor_M2006 Feeding_Disc_Motor;
extern Struct_RobStride_Motor_RS05 Gimbal_Yaw_Motor;
extern Struct_RobStride_Motor_RS05 Gimbal_Pitch_Motor;

extern float Friction_Wheel_Motor_Left_Torque;
extern float Friction_Wheel_Motor_Left_Omega;

extern float Friction_Wheel_Motor_Right_Torque;
extern float Friction_Wheel_Motor_Right_Omega;

extern float Feeding_Disc_Motor_Torque;
extern float Feeding_Disc_Motor_Omega;
extern float Feeding_Disc_Motor_Angle;

extern float Gimbal_Yaw_Motor_Torque;
extern float Gimbal_Yaw_Motor_Omega;
extern float Gimbal_Yaw_Motor_Angle;

extern float Gimbal_Pitch_Motor_Torque;
extern float Gimbal_Pitch_Motor_Omega;
extern float Gimbal_Pitch_Motor_Angle;

typedef enum
{
    RS05_START_STOP,
    RS05_START_SET_MODE,
    RS05_START_ENABLE,
    RS05_START_WAIT_FEEDBACK,
    RS05_START_RUNNING
} RS05_StartStep;

typedef struct
{
    RS05_StartStep step;
    uint32_t feedback_before_enable;
    uint32_t enable_tick;
    volatile uint32_t feedback_tick;
    volatile uint8_t running_ok;
} RS05_StartState;

float Gimbal_Clamp_Current(float value, float abs_max);
void App_Gimbal_Motor_Init(void);
void App_Gimbal_Motor_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer);
void App_Gimbal_Motor_Run(float friction_wheel_motor_left_target_omega,
                          float  friction_wheel_motor_right_target_omega,
                          float feeding_disc_motor_target_omega,
                          float gimbal_yaw_motor_omega,
                          float gimbal_yaw_motor_angle,
                          float gimbal_pitch_motor_angle);

#ifdef __cplusplus
}
#endif
#endif /* GIMBAL_G4_APP_MOTOR_H */
