//
// Created by YLING on 2026/12/4.
//
#include "dvc_RobStride_RS05.h"
#include <string.h>

HAL_StatusTypeDef Private_RobStride_RS05_Enable(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor)
{
    uint8_t data[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t id = (0x3 << 24) | (motor -> host_id << 8) | motor -> motor_id;

    return FDCAN_Send_Data(hfdcan, id, FDCAN_EXTENDED_ID, data);
}

HAL_StatusTypeDef Private_RobStride_RS05_Disable(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor)
{
    uint8_t data[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t id = (0x4 << 24) | (motor -> host_id << 8) | motor -> motor_id;

    return FDCAN_Send_Data(hfdcan, id, FDCAN_EXTENDED_ID, data);
}

HAL_StatusTypeDef Private_RobStride_RS05_Single_Parameter_Write(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor,
    uint16_t index,
    float value)
{
    uint8_t data[8];
    uint32_t id = (0x12 << 24) | (motor -> host_id << 8) | motor -> motor_id;

    data[0] = (uint8_t)(index & 0xFF);
    data[1] = (uint8_t)((index >> 8) & 0xFF);
    data[2] = 0x00;
    data[3] = 0x00;

    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    data[4] = (uint8_t)(bits & 0xFF);
    data[5] = (uint8_t)((bits >> 8) & 0xFF);
    data[6] = (uint8_t)((bits >> 16) & 0xFF);
    data[7] = (uint8_t)((bits >> 24) & 0xFF);

    return FDCAN_Send_Data(hfdcan, id, FDCAN_EXTENDED_ID, data);
}

HAL_StatusTypeDef Private_RobStride_RS05_Set_Mode(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor,
    uint16_t index,
    uint32_t value)
{
    uint8_t data[8];
    uint32_t id = (0x12 << 24) | (motor -> host_id << 8) | motor -> motor_id;

    data[0] = (uint8_t)(index & 0xFF);
    data[1] = (uint8_t)((index >> 8) & 0xFF);
    data[2] = 0x00;
    data[3] = 0x00;
    data[4] = (uint8_t)(value & 0xFF);
    data[5] = (uint8_t)((value >> 8) & 0xFF);
    data[6] = (uint8_t)((value >> 16) & 0xFF);
    data[7] = (uint8_t)((value >> 24) & 0xFF);

    return FDCAN_Send_Data(hfdcan, id, FDCAN_EXTENDED_ID, data);
}

void RobStride_RS05_Init(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor,
    uint8_t id1,
    uint8_t id2)
{
    if (hfdcan->Instance==FDCAN1)
    {
        motor->CAN_Manage_Object = &FDCAN1_Manage_Object;
    }
    else if (hfdcan->Instance==FDCAN2)
    {
        motor->CAN_Manage_Object = &FDCAN2_Manage_Object;
    }
    else if (hfdcan->Instance==FDCAN3)
    {
        motor->CAN_Manage_Object = &FDCAN3_Manage_Object;
    }

    motor -> host_id = id1;
    motor -> motor_id = id2;

    motor->Flag = 0;
    motor->Pre_Flag = 0;
    motor->Rx_Encoder = 0;
    motor->Rx_Omega = 0;
    motor->Rx_Torque = 0;
    motor->Rx_Temperature = 0;
    motor->Pre_Encoder = 0;
    motor->Encoder_Initialized = 0U;
    motor->Motor_Status = Motor_Status_Disable;
    motor->Now_Angle = 0.0f;
    motor->Now_Omega = 0.0f;
    motor->Now_Torque = 0.0f;
    motor->Now_Temperature = 0;
    motor->Target_Angle = 0.0f;
    motor->Target_Omega = 0.0f;
    motor->Target_Torque = 0.0f;
    motor->Out = 0.0f;
    motor->mode_state = 0U;
    motor->fault_bits = 0U;
    motor->recover_tick_ms = 0U;
}

void RobStride_RS05_Output(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor, float value)
{
    Private_RobStride_RS05_Single_Parameter_Write(hfdcan, motor, 0x7006, value);
}

float RobStride_RS05_Get_Now_Angle(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Now_Angle;
}

float RobStride_RS05_Get_Now_Omega(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Now_Omega;
}

float RobStride_RS05_Get_Now_Torque(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Now_Torque;
}

uint8_t RobStride_RS05_Get_Now_Temperature(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Now_Temperature;
}

Enum_Control_Method RobStride_RS05_Get_Control_Method(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Control_Method;
}

float RobStride_RS05_Get_Target_Angle(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Target_Angle;
}

float RobStride_RS05_Get_Target_Omega(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Target_Omega;
}

float RobStride_RS05_Get_Target_Torque(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Target_Torque;
}

float RobStride_RS05_Get_Out(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Out;
}

void RobStride_RS05_Set_Control_Method(Struct_RobStride_Motor_RS05 *motor, Enum_Control_Method control_method)
{
    motor->Control_Method = control_method;
}

void RobStride_RS05_Set_Target_Angle(Struct_RobStride_Motor_RS05 *motor, float target_angle)
{
    motor->Target_Angle = target_angle;
}

void RobStride_RS05_Set_Target_Omega(Struct_RobStride_Motor_RS05 *motor, float target_omega)
{
    motor->Target_Omega = target_omega;
}

void RobStride_RS05_Set_Target_Torque(Struct_RobStride_Motor_RS05 *motor, float target_torque)
{
    motor->Target_Torque = target_torque;
}

void RobStride_RS05_Set_Out(Struct_RobStride_Motor_RS05 *motor, float out)
{
    motor->Out = out;
}

void RobStride_RS05_CAN_RxCpltCallback(Struct_RobStride_Motor_RS05 *motor, uint32_t can_id, uint8_t *Rx_Data)
{
    motor->Flag++;

    motor->Motor_Status = Motor_Status_Enable;
    motor->mode_state = (uint8_t)RS05_ID_MODE_STATE(can_id);
    motor->fault_bits = (uint8_t)RS05_ID_FAULT_BITS(can_id);

    motor->Pre_Encoder = motor->Rx_Encoder;

    motor -> Rx_Encoder = (Rx_Data[0] << 8) | Rx_Data[1];
    motor -> Rx_Omega = (Rx_Data[2] << 8) | Rx_Data[3];
    motor -> Rx_Torque = (Rx_Data[4] << 8) | Rx_Data[5];
    motor -> Rx_Temperature = (Rx_Data[6] << 8) | Rx_Data[7];

    if (motor->Encoder_Initialized == 0U)
    {
        motor->Pre_Encoder = motor->Rx_Encoder;
        motor->Encoder_Initialized = 1U;
    }

    motor -> Now_Angle = (float)motor->Rx_Encoder * (25.14f / 65535.0f) - 12.57f;
    motor -> Now_Omega = (float)motor -> Rx_Omega * (100.0f / 65535.0f) - 50.0f;
    motor -> Now_Torque = ((float)motor -> Rx_Torque * (11.0f  / 65535.0f) -  5.5f) * 1.06f;
    motor -> Now_Temperature = (float)motor -> Rx_Temperature / 10.0f;
}

void RobStride_RS05_TIM_Alive_PeriodElapsedCallback(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor)
{
    (void)hfdcan;

    //判断该时间段内是否接收过电机数据
    if (motor->Flag == motor->Pre_Flag)
    {
        //电机断开连接
        motor->Motor_Status = Motor_Status_Disable;
        Private_RobStride_RS05_Disable(hfdcan, motor);
        motor->mode_state = 0U;
        PID_Set_I_Error(&motor->PID_Angle, 0.0f);
        PID_Set_I_Error(&motor->PID_Omega, 0.0f);
    }
    else
    {
        //电机保持连接
        motor->Motor_Status = Motor_Status_Enable;
    }
    motor->Pre_Flag = motor->Flag;
}

/**
 * @brief RS05电机三环PID控制回调函数, 根据当前控制方式计算输出电流并下发到电机
 *
 * 三环结构：角度环（PID_Angle，输出目标角速度 rad/s）
 *         -> 速度环（PID_Omega，输出目标电流 A）
 *         -> 电流环（RS05 内部 FOC 完成，MCU 通过 Set_iq_ref 给定 iq_ref，单位 A）
 * 当前周期内先刷新角度/角速度/扭矩反馈，再按控制方式串级计算。
 *
 * @param motor Struct_Gimbal_Motor结构体指针
 */
void RobStride_RS05_TIM_PID_PeriodElapsedCallback(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor)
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
            RobStride_RS05_Output(hfdcan, motor, motor->Target_Omega);
        }
        break;
    case Control_Method_OMEGA:
        {
            PID_Set_Target(&motor->PID_Omega, motor->Target_Omega);
            PID_Set_Now(&motor->PID_Omega, motor->Now_Omega);
            PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Omega);
            RobStride_RS05_Output(hfdcan, motor, PID_Get_Out(&motor->PID_Omega));
        }
        break;
    case Control_Method_ANGLE:
        {
            PID_Set_Target(&motor->PID_Angle, motor->Target_Angle);
            PID_Set_Now(&motor->PID_Angle, motor->Now_Angle);
            PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Angle);
            motor->Target_Omega = PID_Get_Out(&motor->PID_Angle);
            PID_Set_Target(&motor->PID_Omega, motor->Target_Omega);
            PID_Set_Now(&motor->PID_Omega, motor->Now_Omega);
            PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Omega);
            RobStride_RS05_Output(hfdcan, motor, PID_Get_Out(&motor->PID_Omega));
        }
        break;
    default:
        {
            RobStride_RS05_Output(hfdcan, motor, 0.0f);
        }
        break;
    }
}

uint8_t RobStride_RS05_TIM_Ensure_Ready(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor)
{
    if (motor == NULL)
    {
        return 0U;
    }

    /* 在线且模式位为 2（Motor 运行态）才算真正使能就绪 */
    if ((motor->Motor_Status == Motor_Status_Enable) && (motor->mode_state == 2U))
    {
        motor->recover_tick_ms = 0U;
        return 1U;
    }

    PID_Reset(&motor->PID_Angle);
    PID_Reset(&motor->PID_Omega);

    if (motor->recover_tick_ms == 0U)
    {
        Private_RobStride_RS05_Set_Mode(hfdcan, motor, 0x7005, 0x3);
    }
    else if (motor->recover_tick_ms == 5U)
    {
        Private_RobStride_RS05_Enable(hfdcan, motor);
    }
    else if ((motor->recover_tick_ms % 10U) == 0U)
    {
        /* 每 10 ms 发一次 0 A 诱导回帧，刷新 Motor_Status 和 mode_state */
        RobStride_RS05_Output(hfdcan, motor, 0.0f);
    }

    motor->recover_tick_ms++;
    if (motor->recover_tick_ms >= 200U)
    {
        motor->recover_tick_ms = 0U; /* 200 ms 后重试下一轮 Set_Mode -> Enable */
    }
    return 0U;
}
