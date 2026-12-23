/**
 * @file dvc_RobStride_RS05.c
 * @brief RobStride RS05 扩展帧收发、反馈解析与周期控制实现。
 * @author YLING
 * @date 2026/12/20
 *
 * 通过 FDCAN 写入运行模式和电流参考值，从反馈帧提取运行状态、故障位及电机测量值。
 * 周期回调使用角度环和速度环计算电流指令，就绪检查负责掉线后的分步恢复。
 */

#include "dvc_RobStride_RS05.h"
#include <math.h>
#include <string.h>

/**
 * @brief 发送 RS05 使能请求。
 *
 * 用主机 ID 和电机 ID 组装类型为 0x03 的扩展帧，返回发送入队状态。实际使能状态由反馈帧确认。
 */
HAL_StatusTypeDef Private_RobStride_RS05_Enable(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor)
{
    uint8_t data[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t id = (0x3 << 24) | (motor -> host_id << 8) | motor -> motor_id;

    return FDCAN_Send_Data(hfdcan, id, FDCAN_EXTENDED_ID, data);
}

/**
 * @brief 发送 RS05 停机请求。
 *
 * 发送类型为 0x04、数据区全零的扩展帧，返回底层发送接口的状态。
 */
HAL_StatusTypeDef Private_RobStride_RS05_Disable(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor)
{
    uint8_t data[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t id = (0x4 << 24) | (motor -> host_id << 8) | motor -> motor_id;

    return FDCAN_Send_Data(hfdcan, id, FDCAN_EXTENDED_ID, data);
}

/**
 * @brief 写入 RS05 的单个浮点参数。
 *
 * 以小端顺序打包 16 位索引和浮点数的 32 位位模式，使用 0x12 扩展帧发送。
 */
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

HAL_StatusTypeDef Private_RobStride_RS05_Single_Parameter_Read(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor,
    uint16_t index)
{
    uint8_t data[8] = {0};
    uint32_t id = (0x11U << 24) | ((uint32_t)motor->host_id << 8) | motor->motor_id;
    data[0] = (uint8_t)(index & 0xFFU);
    data[1] = (uint8_t)((index >> 8) & 0xFFU);
    return FDCAN_Send_Data(hfdcan, id, FDCAN_EXTENDED_ID, data);
}

/**
 * @brief 向 RS05 写入整数形式的模式参数。
 *
 * 按小端顺序写入索引和 32 位整数。选择运行模式时使用索引 0x7005。
 */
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

/**
 * @brief 初始化 RS05 通信与反馈状态。
 *
 * id1 为主机 ID，id2 为电机 ID。绑定总线后复位反馈、控制目标、故障位和恢复计数。
 */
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
    motor->mechPos = 0.0f;
    motor->mechPos_valid = 0U;
}

/**
 * @brief 向 RS05 发送电流参考值。
 *
 * 以浮点数写入参数 0x7006，单位为 A。调用方应在发送前完成电流限幅。
 */
void RobStride_RS05_Output(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor, float value)
{
    Private_RobStride_RS05_Single_Parameter_Write(hfdcan, motor, 0x7006, value);
}

/**
 * @brief 读取 RS05 机械角。
 *
 * 返回最近一帧编码器读数线性换算的角度（rad），驱动未在此基础上累计圈数。
 */
float RobStride_RS05_Get_Now_Angle(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Now_Angle;
}

/**
 * @brief 读取 RS05 角速度。
 *
 * 返回由 16 位反馈值映射到 −50 至 50 rad/s 的结果。
 */
float RobStride_RS05_Get_Now_Omega(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Now_Omega;
}

/**
 * @brief 读取 RS05 扭矩反馈。
 *
 * 反馈原始值映射到 −5.5 至 5.5 后再乘以 1.06，返回已修正的数值。
 */
float RobStride_RS05_Get_Now_Torque(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Now_Torque;
}

/**
 * @brief 读取 RS05 的整数温度。
 *
 * 接口按 uint8_t 返回摄氏温度，需要保留小数时可读取 Now_Temperature 字段。
 */
uint8_t RobStride_RS05_Get_Now_Temperature(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Now_Temperature;
}

/**
 * @brief 读取 RS05 的本地控制方式。
 *
 * 返回周期控制所选的计算分支，电机回传的运行状态另存于 mode_state。
 */
Enum_Control_Method RobStride_RS05_Get_Control_Method(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Control_Method;
}

/**
 * @brief 读取 RS05 的目标角度。
 *
 * 返回本地角度环保存的参考角（rad），与角度反馈使用同一基准。
 */
float RobStride_RS05_Get_Target_Angle(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Target_Angle;
}

/**
 * @brief 读取 RS05 的目标角速度字段。
 *
 * 速度环使用 rad/s。角度模式会将角度环输出写入该字段。
 */
float RobStride_RS05_Get_Target_Omega(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Target_Omega;
}

/**
 * @brief 读取 RS05 的目标扭矩字段。
 *
 * 返回本地缓存的 Target_Torque，当前周期控制的扭矩分支实际读取 Target_Omega。
 */
float RobStride_RS05_Get_Target_Torque(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Target_Torque;
}

/**
 * @brief 读取 RS05 的本地输出缓存。
 *
 * 返回 Out 字段。直接调用电流发送接口不会把发送值写回该字段。
 */
float RobStride_RS05_Get_Out(Struct_RobStride_Motor_RS05 *motor)
{
    return motor->Out;
}

/**
 * @brief 设置 RS05 的本地控制方式。
 *
 * 下次周期计算按该方式选择控制分支，电机运行模式需通过参数写入接口另外设置。
 */
void RobStride_RS05_Set_Control_Method(Struct_RobStride_Motor_RS05 *motor, Enum_Control_Method control_method)
{
    motor->Control_Method = control_method;
}

/**
 * @brief 设置 RS05 角度环目标。
 *
 * 单位为 rad，角度模式下根据目标与反馈之差计算速度环参考值。
 */
void RobStride_RS05_Set_Target_Angle(Struct_RobStride_Motor_RS05 *motor, float target_angle)
{
    motor->Target_Angle = target_angle;
}

/**
 * @brief 设置 RS05 的目标角速度字段。
 *
 * 速度模式将此值用作角速度参考（rad/s），角度模式会用外环计算结果覆盖它。
 */
void RobStride_RS05_Set_Target_Omega(Struct_RobStride_Motor_RS05 *motor, float target_omega)
{
    motor->Target_Omega = target_omega;
}

/**
 * @brief 设置 RS05 的目标扭矩字段。
 *
 * 仅写入本地 Target_Torque，当前周期控制的扭矩分支未读取此字段。
 */
void RobStride_RS05_Set_Target_Torque(Struct_RobStride_Motor_RS05 *motor, float target_torque)
{
    motor->Target_Torque = target_torque;
}

/**
 * @brief 更新 RS05 的本地输出缓存。
 *
 * 仅修改 Out 字段，向电机写入电流需调用 RobStride_RS05_Output。
 */
void RobStride_RS05_Set_Out(Struct_RobStride_Motor_RS05 *motor, float out)
{
    motor->Out = out;
}

/**
 * @brief 解析 RS05 扩展帧反馈。
 *
 * 从标识符提取运行状态和故障位，按大端顺序解码 8 字节数据并更新角度、角速度、扭矩及温度。
 */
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

/**
 * @brief 根据 RS05 接收计数更新在线状态。
 *
 * 两次检测之间没有新反馈时清除运行状态，并将角度环与速度环积分误差置零。
 */
void RobStride_RS05_TIM_Alive_PeriodElapsedCallback(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor)
{
    (void)hfdcan;

    //判断该时间段内是否接收过电机数据
    if (motor->Flag == motor->Pre_Flag)
    {
        //电机断开连接
        motor->Motor_Status = Motor_Status_Disable;
        motor->mode_state = 0U;
        motor->mechPos = 0.0f;
        motor->mechPos_valid = 0U;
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
 * @brief 按 RS05 控制方式计算并发送电流指令。
 *
 * 角度模式串联角度环与速度环，速度模式直接使用速度环输出。
 * 当前扭矩分支将 Target_Omega 作为电流值传给输出接口，开环分支不发送指令。
 *
 * @param hfdcan 发送电流指令的 FDCAN 句柄。
 * @param motor 已初始化的 RS05 电机对象。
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

/**
 * @brief 检查 RS05 是否就绪并推进恢复流程。
 *
 * 在线且反馈状态为 2 时返回 1。否则复位两个 PID，分步请求电流模式、使能并发送零电流。
 * 恢复计数每次调用递增一次，按 1 ms 周期调度时每 200 ms 重试一轮。
 */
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

void RobStride_RS05_Param_RxCpltCallback(Struct_RobStride_Motor_RS05 *motor, const uint8_t *Rx_Data)
{
    uint16_t index = (uint16_t)Rx_Data[0] | ((uint16_t)Rx_Data[1] << 8);
    if (index == 0x7019U)
    {
        float val = 0.0f;
        memcpy(&val, &Rx_Data[4], sizeof(val));
        if (isfinite(val))
        {
            motor->mechPos = val;
            motor->mechPos_valid = 1U;
            motor->Flag++;
            motor->Motor_Status = Motor_Status_Enable;
        }
    }
}
