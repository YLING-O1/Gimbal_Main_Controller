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
#include "dvc_RS05.h"
#include "alg_PID.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RS05_HOST_CAN_ID  0xFD

typedef struct
{
    Struct_RS05_Motor_Manage_Object *Gimbal_Motor;
    Struct_RS05_Parameter *RS05_Motor;
    Struct_PID PID_Angle;
    Struct_PID PID_Omega;
    Enum_Control_Method Control_Method;
    Enum_Motor_Status RS05_Status;

    float Now_Torque;
    float Now_Omega;
    float Now_Angle;

    //电机状态的标志位
    uint32_t Flag;
    //电机上一次状态的标志位
    uint32_t Pre_Flag;
} Struct_Gimbal_Motor;

extern Struct_RM_Motor_M3508 Friction_Wheel_Motor_Left;
extern Struct_RM_Motor_M3508 Friction_Wheel_Motor_Right;
extern Struct_RM_Motor_M2006 Feeding_Disc_Motor;
extern Struct_Gimbal_Motor Gimbal_Yaw_Motor;
extern Struct_Gimbal_Motor Gimbal_Pitch_Motor;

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

void App_Gimbal_Motor_Init(void);
void App_Gimbal_Motor_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer);
void App_Gimbal_Motor_Run(float friction_wheel_motor_left_target_omega,
                          float  friction_wheel_motor_right_target_omega,
                          float feeding_disc_motor_target_omega,
                          float gimbal_yaw_motor_target_omega,
                          float gimbal_yaw_motor_target_angle,
                          float gimbal_pitch_motor_target_angle);


void RS05_Set_Control_Method(Struct_Gimbal_Motor *motor, Enum_Control_Method control_method);
void RS05_TIM_Alive_PeriodElapsedCallback(Struct_Gimbal_Motor *motor);
void RS05_TIM_PID_PeriodElapsedCallback(Struct_Gimbal_Motor *motor);


#ifdef __cplusplus
}
#endif
#endif /* GIMBAL_G4_APP_MOTOR_H */
