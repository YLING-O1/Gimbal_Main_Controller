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
#include "app_gimbal.h"
#include "app_motor.h"

Struct_RM_Motor_M3508 Friction_Wheel_Motor_Left;
Struct_RM_Motor_M3508 Friction_Wheel_Motor_Right;
Struct_RM_Motor_M2006 Feeding_Disc_Motor;

static RS05_Motor_Manage_Object yaw_RS05;
static RS05_Motor_Manage_Object pitch_RS05;

Struct_Gimbal_Motor Gimbal_Yaw_Motor   = { .Gimbal_Motor = &yaw_RS05 };
Struct_Gimbal_Motor Gimbal_Pitch_Motor = { .Gimbal_Motor = &pitch_RS05 };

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

void App_Gimbal_Motor_Init(void)
{
    CAN_Init(&hfdcan2, App_Gimbal_Motor_Callback);

    //两个摩擦轮电机
    DJI_M3508_Init(&hfdcan2, &Friction_Wheel_Motor_Left, RM_Motor_ID_0x205, Control_Method_OMEGA,
                   1, 10.0f);
    DJI_M3508_Init(&hfdcan2, &Friction_Wheel_Motor_Right, RM_Motor_ID_0x206, Control_Method_OMEGA,
                   1.0f, 10.0f);

    PID_Init(&Friction_Wheel_Motor_Left.PID_Omega, 500.0f, 0.001f, 0.0f, 0.0f, 2000.0f,
             5000.0f, 0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             0.0f, 0.0f, 0.0f, PID_D_First_Enable);
    PID_Init(&Friction_Wheel_Motor_Right.PID_Omega, 500.0f, 0.001f, 0.0f, 0.0f, 2000.0f,
             5000.0f, 0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             0.0f, 0.0f, 0.0f, PID_D_First_Enable);

    //拨弹盘电机
    DJI_M2006_Init(&hfdcan2, &Feeding_Disc_Motor, RM_Motor_ID_0x207, Control_Method_OMEGA,
                   36.0f, 4.0f);

    PID_Init(&Feeding_Disc_Motor.PID_Omega, 50.0f, 0.001f, 0.0f, 0.0f, 1000.0f,
             5000.0f, 0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             0.0f, 0.0f, 0.0f, PID_D_First_Enable);
    PID_Init(&Feeding_Disc_Motor.PID_Angle, 5.0f, 0.0f, 0.0f, 0.0f, 0.5f,
             2.0f, 0.001f, 0.005f, PID_Dead_Zone_Continuous_Disable,
             0.0f, 0.0f, 0.0f, PID_D_First_Enable);

    //云台Yaw轴电机和Pitch轴电机
    Gimbal_Yaw_Motor.Gimbal_Motor->HOST_CAN_ID = RS05_HOST_CAN_ID;
    Gimbal_Yaw_Motor.Gimbal_Motor->MOTOR_CAN_ID = 0x11;
    PID_Init(&Gimbal_Yaw_Motor.PID_Omega, 1.0f, 0.0f, 0.0f, 0.0f,
             0.5f, 2.0f,                                                    // 积分输出限幅、总输出限幅：A
             0.001f, 0.0f,                                                       // 计算周期：s；速度死区：rad/s
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,// 关闭变速积分、积分分离
             PID_D_First_Enable);
    PID_Init(&Gimbal_Yaw_Motor.PID_Angle, 1.0f, 0.0f, 0.0f, 0.0f,
             0.1f, 1.0f,                                                    // 积分输出限幅、总输出限幅：rad/s
             0.001f, 0.0f,                                                       // 计算周期：s；角度死区：rad
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,// 关闭变速积分、积分分离
             PID_D_First_Enable);


    Gimbal_Pitch_Motor.Gimbal_Motor->HOST_CAN_ID = RS05_HOST_CAN_ID;
    Gimbal_Pitch_Motor.Gimbal_Motor->MOTOR_CAN_ID = 0x12;
    PID_Init(&Gimbal_Pitch_Motor.PID_Omega, 0.0f, 0.0f, 0.0f, 0.0f,
             0.5f, 2.0f,                                                    // 积分输出限幅、总输出限幅：A
             0.001f, 0.0f,                                                       // 计算周期：s；速度死区：rad/s
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,// 关闭变速积分、积分分离
             PID_D_First_Enable);
    PID_Init(&Gimbal_Pitch_Motor.PID_Angle, 0.0f, 0.0f, 0.0f, 0.0f,
             0.1f, 1.0f,                                                    // 积分输出限幅、总输出限幅：rad/s
             0.001f, 0.0f,                                                       // 计算周期：s；角度死区：rad
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,// 关闭变速积分、积分分离
             PID_D_First_Enable);

    if (Gimbal_Yaw_Motor.Gimbal_Motor == NULL) return;
    if (Gimbal_Pitch_Motor.Gimbal_Motor == NULL) return;

    // RS05_Set_Control_Method(&Gimbal_Yaw_Motor, Control_Method_ANGLE);
    // RS05_Set_Control_Method(&Gimbal_Pitch_Motor, Control_Method_ANGLE);

    RS05_Motor_Stop(&hfdcan2, Gimbal_Yaw_Motor.Gimbal_Motor);
    RS05_Motor_Stop(&hfdcan2, Gimbal_Pitch_Motor.Gimbal_Motor);

    Set_Mode(&hfdcan2, 3, Gimbal_Yaw_Motor.Gimbal_Motor);
    Set_Mode(&hfdcan2, 3, Gimbal_Pitch_Motor.Gimbal_Motor);

    RS05_Motor_Enable(&hfdcan2, Gimbal_Yaw_Motor.Gimbal_Motor);
    RS05_Motor_Enable(&hfdcan2, Gimbal_Pitch_Motor.Gimbal_Motor);

    Set_iq_ref(&hfdcan2, 0.0f, Gimbal_Yaw_Motor.Gimbal_Motor);
    Set_iq_ref(&hfdcan2, 0.0f, Gimbal_Pitch_Motor.Gimbal_Motor);

}

void App_Gimbal_Motor_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer)
{
    if (Rx_Buffer->Header.RxFrameType != FDCAN_DATA_FRAME || Rx_Buffer->Header.DataLength != FDCAN_DLC_BYTES_8)
    {
        return;
    }

    if (Rx_Buffer->Header.IdType == FDCAN_EXTENDED_ID)
    {
        const uint32_t id = Rx_Buffer->Header.Identifier;
        const uint8_t motor_id = (uint8_t)(id >> 8);
        const uint8_t host_id = (uint8_t)id;

        const uint32_t frame_type = GET_CAN_REPLY_FRAME(id);
        if ((frame_type != 0x02U && frame_type != 0x18U) ||
            host_id != RS05_HOST_CAN_ID)
        {
            return;
        }

        RS05_Motor_Manage_Object *yaw = Gimbal_Yaw_Motor.Gimbal_Motor;
        RS05_Motor_Manage_Object *pitch = Gimbal_Pitch_Motor.Gimbal_Motor;

        if (motor_id == yaw->MOTOR_CAN_ID)
        {
            CAN_RS05_Call_Back(Rx_Buffer, yaw);
            Gimbal_Yaw_Motor_Angle  = RS05_Get_Now_Angle(yaw);
            Gimbal_Yaw_Motor_Omega  = RS05_Get_Now_Omega(yaw);
            Gimbal_Yaw_Motor_Torque = RS05_Get_Now_Torque(yaw);
            Gimbal_Yaw_Motor.Flag++;
        }
        else if (motor_id == pitch->MOTOR_CAN_ID)
        {
            CAN_RS05_Call_Back(Rx_Buffer, pitch);
            Gimbal_Pitch_Motor_Angle  = RS05_Get_Now_Angle(pitch);
            Gimbal_Pitch_Motor_Omega  = RS05_Get_Now_Omega(pitch);
            Gimbal_Pitch_Motor_Torque = RS05_Get_Now_Torque(pitch);
            Gimbal_Pitch_Motor.Flag++;
        }
        return;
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

void App_Gimbal_Motor_Run(float friction_wheel_motor_left_target_omega, float  friction_wheel_motor_right_target_omega,
                          float feeding_disc_motor_target_omega,
                          float gimbal_yaw_motor_target_omega, float gimbal_yaw_motor_target_angle,
                          float gimbal_pitch_motor_target_angle)
{
    DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Left, friction_wheel_motor_left_target_omega);
    DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Right, friction_wheel_motor_right_target_omega);

    DJI_M2006_Set_Target_Omega(&Feeding_Disc_Motor, feeding_disc_motor_target_omega);

    RS05_Set_Target_Omega(Gimbal_Yaw_Motor.Gimbal_Motor, gimbal_yaw_motor_target_omega);
    RS05_Set_Target_Angle(Gimbal_Yaw_Motor.Gimbal_Motor, gimbal_yaw_motor_target_angle);
    RS05_Set_Target_Angle(Gimbal_Pitch_Motor.Gimbal_Motor, gimbal_pitch_motor_target_angle);

}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        /* TIM6 为 1 ms 周期，每 100 次检查一次摩擦轮在线状态。 */
        static uint16_t friction_alive_count = 0U;
        if (++friction_alive_count >= 100U)
        {
            friction_alive_count = 0U;

            DJI_M3508_TIM_Alive_PeriodElapsedCallback(&Friction_Wheel_Motor_Left);
            DJI_M3508_TIM_Alive_PeriodElapsedCallback(&Friction_Wheel_Motor_Right);
            DJI_M2006_TIM_Alive_PeriodElapsedCallback(&Feeding_Disc_Motor);
            RS05_TIM_Alive_PeriodElapsedCallback(&Gimbal_Yaw_Motor);
            RS05_TIM_Alive_PeriodElapsedCallback(&Gimbal_Pitch_Motor);
        }


        DJI_M3508_TIM_PID_PeriodElapsedCallback(&Friction_Wheel_Motor_Left);
        DJI_M3508_TIM_PID_PeriodElapsedCallback(&Friction_Wheel_Motor_Right);
        DJI_M2006_TIM_PID_PeriodElapsedCallback(&Feeding_Disc_Motor);
        RS05_TIM_PID_PeriodElapsedCallback(&Gimbal_Yaw_Motor);
        RS05_TIM_PID_PeriodElapsedCallback(&Gimbal_Pitch_Motor);

        TIM_FDCAN_PeriodElapsedCallback();
    }
}

void RS05_Set_Control_Method(Struct_Gimbal_Motor *motor, Enum_Control_Method control_method)
{
    motor->Control_Method = control_method;
}

void RS05_TIM_Alive_PeriodElapsedCallback(Struct_Gimbal_Motor *motor)
{
    //判断该时间段内是否接收过电机数据
    if (motor->Flag == motor->Pre_Flag)
    {
        //电机断开连接
        motor->RS05_Status = Motor_Status_Disable;
        PID_Set_I_Error(&motor->PID_Angle, 0.0f);
        PID_Set_I_Error(&motor->PID_Omega, 0.0f);
    }
    else
    {
        //电机保持连接
        motor->RS05_Status = Motor_Status_Enable;
    }
    motor->Pre_Flag = motor->Flag;
}

void RS05_TIM_PID_PeriodElapsedCallback(Struct_Gimbal_Motor *motor)
{
    switch (motor->Control_Method)
    {
    case Control_Method_OPENLOOP:
        {

        }
    break;
        //默认闭环扭矩控制
    case Control_Method_TORQUE:
        {
            Set_iq_ref(&hfdcan2, motor->Gimbal_Motor->Target_Torque, motor->Gimbal_Motor);
        }
    break;
    case Control_Method_OMEGA:
        {
            PID_Set_Target(&motor->PID_Omega, motor->Gimbal_Motor->Target_Omega);
            PID_Set_Now(&motor->PID_Omega, motor->Now_Omega);
            PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Omega);
            Set_iq_ref(&hfdcan2, motor->Gimbal_Motor->Target_Torque, motor->Gimbal_Motor);
        }
    break;
    case Control_Method_ANGLE:
        {
            PID_Set_Target(&motor->PID_Angle, motor->Gimbal_Motor->Target_Angle);
            PID_Set_Now(&motor->PID_Angle, motor->Now_Angle);
            PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Angle);
            motor->Gimbal_Motor->Target_Omega = PID_Get_Out(&motor->PID_Angle);
            PID_Set_Target(&motor->PID_Omega, motor->Gimbal_Motor->Target_Omega);
            PID_Set_Now(&motor->PID_Omega, motor->Now_Omega);
            PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Omega);
            Set_iq_ref(&hfdcan2, motor->Gimbal_Motor->Target_Torque, motor->Gimbal_Motor);
        }
    break;
    default:
        {
            Set_iq_ref(&hfdcan2, motor->Gimbal_Motor->Target_Torque, motor->Gimbal_Motor);
        }
    break;
    }
    Set_iq_ref(&hfdcan2, motor->Gimbal_Motor->Target_Torque, motor->Gimbal_Motor);
}
