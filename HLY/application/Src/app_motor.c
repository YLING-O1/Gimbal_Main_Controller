/**
 * @file app_motor.c
 * @brief 发射机构与云台电机初始化、CAN 反馈分发和周期控制实现。
 * @author YLING
 * @date 2026/11/15
 *
 * 管理 CAN2 上的 M3508、M2006 和 RS05 电机对象，设置目标并更新反馈变量。
 * 在 TIM6 周期回调中执行在线检测、PID 计算及 CAN 报文发送。
 */

#include "stm32g4xx_hal.h"
#include "alg_PID.h"
#include "app_motor.h"

Struct_RM_Motor_M3508 Friction_Wheel_Motor_Left;
Struct_RM_Motor_M3508 Friction_Wheel_Motor_Right;
Struct_RM_Motor_M2006 Feeding_Disc_Motor;

Struct_RobStride_Motor_RS05 Gimbal_Yaw_Motor;
Struct_RobStride_Motor_RS05 Gimbal_Pitch_Motor;

//以下定义的参数用于调电机PID
float Friction_Wheel_Motor_Left_Torque = 0.0f;
float Friction_Wheel_Motor_Left_Omega = 0.0f;

float Friction_Wheel_Motor_Right_Torque = 0.0f;
float Friction_Wheel_Motor_Right_Omega = 0.0f;

float Feeding_Disc_Motor_Torque = 0.0f;
float Feeding_Disc_Motor_Omega = 0.0f;
float Feeding_Disc_Motor_Angle = 0.0f;

float Gimbal_Yaw_Motor_Torque = 0.0f;
float Gimbal_Yaw_Motor_Omega = 0.0f;
float Gimbal_Yaw_Motor_Angle = 0.0f;

float Gimbal_Pitch_Motor_Torque = 0.0f;
float Gimbal_Pitch_Motor_Omega = 0.0f;
float Gimbal_Pitch_Motor_Angle = 0.0f;

static void RS05_Init_Wait_TxSlot(FDCAN_HandleTypeDef *hfdcan)
{
    uint32_t start = HAL_GetTick();
    while (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
    {
        if ((HAL_GetTick() - start) >= 5U)
        {
            break;
        }
    }
}

float Gimbal_Clamp_Current(float value, float abs_max)
{
    if (!isfinite(value))
    {
        return 0.0f;
    }
    if (value > abs_max)
    {
        return abs_max;
    }
    if (value < -abs_max)
    {
        return -abs_max;
    }
    return value;
}

void App_Gimbal_Motor_Init(void)
{
    CAN_Init(&hfdcan2, App_Gimbal_Motor_Callback);

    //两个摩擦轮电机
    DJI_M3508_Init(&hfdcan2, &Friction_Wheel_Motor_Left, RM_Motor_ID_0x205, Control_Method_OMEGA,
                   1.0f, 10.0f);
    DJI_M3508_Init(&hfdcan2, &Friction_Wheel_Motor_Right, RM_Motor_ID_0x206, Control_Method_OMEGA,
                   1.0f, 10.0f);
    PID_Init(&Friction_Wheel_Motor_Left.PID_Omega, 100.0f, 0.0f, 0.0f, 0.0f, 2000.0f,
             10000.0f, 0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             0.0f, 0.0f, 0.0f, PID_D_First_Enable);
    PID_Init(&Friction_Wheel_Motor_Right.PID_Omega, 100.0f, 0.0f, 0.0f, 0.0f, 2000.0f,
             10000.0f, 0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             0.0f, 0.0f, 0.0f, PID_D_First_Enable);

    //拨弹盘电机
    DJI_M2006_Init(&hfdcan2, &Feeding_Disc_Motor, RM_Motor_ID_0x207, Control_Method_OMEGA,
                   36.0f, 4.0f);
    PID_Init(&Feeding_Disc_Motor.PID_Omega, 500.0f, 0.001f, 0.0f, 0.0f, 1000.0f,
             5000.0f, 0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             0.0f, 0.0f, 0.0f, PID_D_First_Enable);
    PID_Init(&Feeding_Disc_Motor.PID_Angle, 50.0f, 0.0f, 0.0f, 0.0f, 0.5f,
             2.0f, 0.001f, 0.005f, PID_Dead_Zone_Continuous_Disable,
             0.0f, 0.0f, 0.0f, PID_D_First_Enable);

    //云台Yaw轴电机和Pitch轴电机
    RobStride_RS05_Init(&hfdcan2, &Gimbal_Yaw_Motor, 0xFD, 0x0B);
    PID_Init(&Gimbal_Yaw_Motor.PID_Omega, 2.5f, 8.0f, 0.0f, 0.0f,
             2.0f, 10.0f,                                                    // 积分输出限幅、总输出限幅：A
             0.001f, 0.0f,                                                        // 计算周期：s；速度死区：rad/s
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f, // 关闭变速积分、积分分离
             PID_D_First_Enable);
    PID_Init(&Gimbal_Yaw_Motor.PID_Angle, 1.0f, 0.0f, 0.0f, 0.0f,
             0.1f, 4.0f,                                                     // 积分输出限幅、总输出限幅：rad/s
             0.001f, 0.0f,                                                        // 计算周期：s；角度死区：rad
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f, // 关闭变速积分、积分分离
             PID_D_First_Enable);
    RobStride_RS05_Set_Control_Method(&Gimbal_Yaw_Motor, Control_Method_OMEGA);
    RS05_Init_Wait_TxSlot(&hfdcan2);
    Private_RobStride_RS05_Set_Mode(&hfdcan2, &Gimbal_Yaw_Motor, 0x7005, 0x3);
    HAL_Delay(2);
    RS05_Init_Wait_TxSlot(&hfdcan2);
    Private_RobStride_RS05_Enable(&hfdcan2, &Gimbal_Yaw_Motor);
    HAL_Delay(2);

    RobStride_RS05_Init(&hfdcan2, &Gimbal_Pitch_Motor, 0xFD, 0x0C);
    PID_Init(&Gimbal_Pitch_Motor.PID_Omega, 1.0f, 0.0f, 0.0f, 0.0f,
             0.5f, 2.0f,                                                     // 积分输出限幅、总输出限幅：A
             0.001f, 0.0f,                                                        // 计算周期：s；速度死区：rad/s
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f, // 关闭变速积分、积分分离
             PID_D_First_Enable);
    PID_Init(&Gimbal_Pitch_Motor.PID_Angle, 1.0f, 0.0f, 0.0f, 0.0f,
             0.1f, 1.0f,                                                     // 积分输出限幅、总输出限幅：rad/s
             0.001f, 0.0f,                                                        // 计算周期：s；角度死区：rad
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f, // 关闭变速积分、积分分离
             PID_D_First_Enable);
    RobStride_RS05_Set_Control_Method(&Gimbal_Pitch_Motor, Control_Method_ANGLE);
    RS05_Init_Wait_TxSlot(&hfdcan2);
    Private_RobStride_RS05_Set_Mode(&hfdcan2, &Gimbal_Pitch_Motor, 0x7005, 0x3);
    HAL_Delay(2);
    RS05_Init_Wait_TxSlot(&hfdcan2);
    Private_RobStride_RS05_Enable(&hfdcan2, &Gimbal_Pitch_Motor);
    HAL_Delay(2);
}

void App_Gimbal_Motor_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer)
{
    if (Rx_Buffer->Header.RxFrameType != FDCAN_DATA_FRAME || Rx_Buffer->Header.DataLength != FDCAN_DLC_BYTES_8)
    {
        return;
    }

    if (Rx_Buffer->Header.IdType == FDCAN_EXTENDED_ID)
    {
        uint32_t id = Rx_Buffer->Header.Identifier;
        if (BIT28_BIT24(id) != 0x02U || BIT7_BIT0(id) != 0xFD)
        {
            return;
        }

        switch (BIT15_BIT8(id))
        {
        case 0x0B:
            RobStride_RS05_CAN_RxCpltCallback(&Gimbal_Yaw_Motor, id, Rx_Buffer->Rx_Data);
            Gimbal_Yaw_Motor_Angle  = RobStride_RS05_Get_Now_Angle(&Gimbal_Yaw_Motor);
            Gimbal_Yaw_Motor_Omega  = RobStride_RS05_Get_Now_Omega(&Gimbal_Yaw_Motor);
            Gimbal_Yaw_Motor_Torque = RobStride_RS05_Get_Now_Torque(&Gimbal_Yaw_Motor);
            break;
        case 0x0C:
            RobStride_RS05_CAN_RxCpltCallback(&Gimbal_Pitch_Motor, id, Rx_Buffer->Rx_Data);
            Gimbal_Pitch_Motor_Angle  = RobStride_RS05_Get_Now_Angle(&Gimbal_Pitch_Motor);
            Gimbal_Pitch_Motor_Omega  = RobStride_RS05_Get_Now_Omega(&Gimbal_Pitch_Motor);
            Gimbal_Pitch_Motor_Torque = RobStride_RS05_Get_Now_Torque(&Gimbal_Pitch_Motor);
            break;
        default:
            break;
        }
    }

    switch (Rx_Buffer->Header.Identifier)
    {
        case 0x205:
            DJI_M3508_CAN_RxCpltCallback(&Friction_Wheel_Motor_Left, Rx_Buffer->Rx_Data);
            Friction_Wheel_Motor_Left_Torque = DJI_M3508_Get_Now_Torque(&Friction_Wheel_Motor_Left);
            Friction_Wheel_Motor_Left_Omega = DJI_M3508_Get_Now_Omega(&Friction_Wheel_Motor_Left);
            break;
        case 0x206:
            DJI_M3508_CAN_RxCpltCallback(&Friction_Wheel_Motor_Right, Rx_Buffer->Rx_Data);
            Friction_Wheel_Motor_Right_Torque = DJI_M3508_Get_Now_Torque(&Friction_Wheel_Motor_Right);
            Friction_Wheel_Motor_Right_Omega = DJI_M3508_Get_Now_Omega(&Friction_Wheel_Motor_Right);
            break;
        case 0x207:
            DJI_M2006_CAN_RxCpltCallback(&Feeding_Disc_Motor, Rx_Buffer->Rx_Data);
            Feeding_Disc_Motor_Torque = DJI_M2006_Get_Now_Torque(&Feeding_Disc_Motor);
            Feeding_Disc_Motor_Omega = DJI_M2006_Get_Now_Omega(&Feeding_Disc_Motor);
            Feeding_Disc_Motor_Angle = DJI_M2006_Get_Now_Angle(&Feeding_Disc_Motor);
            break;
        default:
            break;
    }
}

void App_Gimbal_Motor_Run(float friction_wheel_motor_left_target_omega,
                          float  friction_wheel_motor_right_target_omega,
                          float feeding_disc_motor_target_omega,
                          float gimbal_yaw_motor_omega,
                          float gimbal_yaw_motor_angle,
                          float gimbal_pitch_motor_angle)
{
    DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Left, friction_wheel_motor_left_target_omega);
    DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Right, friction_wheel_motor_right_target_omega);

    DJI_M2006_Set_Target_Omega(&Feeding_Disc_Motor, feeding_disc_motor_target_omega);

    RobStride_RS05_Set_Target_Omega(&Gimbal_Yaw_Motor, gimbal_yaw_motor_omega);
    //RobStride_RS05_Set_Target_Angle(&Gimbal_Yaw_Motor, gimbal_yaw_motor_angle);
    RobStride_RS05_Set_Target_Angle(&Gimbal_Pitch_Motor, gimbal_pitch_motor_angle);
}
