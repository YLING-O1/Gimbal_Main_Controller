/**
 * @file dvc_YHorizon_JM.c
 * @brief YHorizon-JM 关节电机反馈解析、协议管理与闭环控制实现。
 * @author YLING
 * @date 2026/12/11
 *
 * 依据 Motor CAN Protocol V1.0（固件 1.6）实现 8 字节小端标准帧编解码。
 * 保留与 DJI M3508 一致的初始化、Getter/Setter、在线检测与周期 PID 控制接口，
 * 同时提供模式切换、增益下发、关桥停机、置零、清故障及状态/电流查询接口。
 */

#include "dvc_YHorizon_JM.h"
#include <string.h>

/* ==================== 内部静态工具函数 ==================== */

static int32_t YH_JM_Round_To_I32(float value)
{
    if (value >= 0.0f)
    {
        return (int32_t)(value + 0.5f);
    }
    return (int32_t)(value - 0.5f);
}

static int16_t YH_JM_Clamp_I16(float value)
{
    int32_t raw = YH_JM_Round_To_I32(value);
    if (raw > 32767)
    {
        return 32767;
    }
    if (raw < -32768)
    {
        return -32768;
    }
    return (int16_t)raw;
}

static uint16_t YH_JM_Clamp_U16(float value)
{
    int32_t raw = YH_JM_Round_To_I32(value);
    if (raw < 0)
    {
        return 0U;
    }
    if (raw > 65535)
    {
        return 65535U;
    }
    return (uint16_t)raw;
}

static void YH_JM_Put_I16_LE(uint8_t *buf, int16_t value)
{
    memcpy(buf, &value, sizeof(value));
}

static void YH_JM_Put_U16_LE(uint8_t *buf, uint16_t value)
{
    memcpy(buf, &value, sizeof(value));
}

static void YH_JM_Put_I32_LE(uint8_t *buf, int32_t value)
{
    memcpy(buf, &value, sizeof(value));
}

static void YH_JM_Put_U32_LE(uint8_t *buf, uint32_t value)
{
    memcpy(buf, &value, sizeof(value));
}

static int16_t YH_JM_Get_I16_LE(const uint8_t *buf)
{
    int16_t value;
    memcpy(&value, buf, sizeof(value));
    return value;
}

static uint16_t YH_JM_Get_U16_LE(const uint8_t *buf)
{
    uint16_t value;
    memcpy(&value, buf, sizeof(value));
    return value;
}

static int32_t YH_JM_Get_I32_LE(const uint8_t *buf)
{
    int32_t value;
    memcpy(&value, buf, sizeof(value));
    return value;
}

static uint8_t YH_JM_Next_Seq(Struct_YHorizon_Motor_JM *motor)
{
    motor->Seq++;
    return motor->Seq;
}

static FDCAN_HandleTypeDef *YH_JM_Get_Handle(Struct_YHorizon_Motor_JM *motor)
{
    if (motor == NULL)
    {
        return NULL;
    }
    if (motor->FDCAN_Handler != NULL)
    {
        return motor->FDCAN_Handler;
    }
    if (motor->CAN_Manage_Object != NULL)
    {
        return motor->CAN_Manage_Object->FDCAN_Handler;
    }
    return NULL;
}

static HAL_StatusTypeDef YH_JM_Send_Mgmt(Struct_YHorizon_Motor_JM *motor, uint8_t cmd, uint8_t arg)
{
    FDCAN_HandleTypeDef *hfdcan = YH_JM_Get_Handle(motor);
    uint8_t tx_data[8] = {0};

    if (hfdcan == NULL)
    {
        return HAL_ERROR;
    }

    tx_data[0] = cmd;
    tx_data[1] = YH_JM_Next_Seq(motor);
    tx_data[2] = arg;

    return FDCAN_Send_Data(hfdcan, YH_JM_CAN_ID_MGMT + motor->Motor_ID, FDCAN_STANDARD_ID, tx_data);
}

/* ==================== 初始化与输出接口 ==================== */

/**
 * @brief 初始化 YHorizon-JM 关节电机
 *
 * @param hfdcan FDCAN 句柄
 * @param motor YHorizon-JM 电机结构体指针
 * @param motor_id 电机节点 ID (1 ~ 63)
 * @param control_method MCU 侧控制方式 (TORQUE / OMEGA / ANGLE / OPENLOOP)
 * @param torque_max 输出轴最大力矩限幅, N*m (建议按实际电源/负载设置, 如 5.0f)
 */
void YHorizon_JM_Init(FDCAN_HandleTypeDef *hfdcan, Struct_YHorizon_Motor_JM *motor, uint8_t motor_id,
                      Enum_Control_Method control_method, float torque_max)
{
    if (hfdcan == NULL || motor == NULL)
    {
        return;
    }

    if (hfdcan->Instance == FDCAN1)
    {
        motor->CAN_Manage_Object = &FDCAN1_Manage_Object;
    }
    else if (hfdcan->Instance == FDCAN2)
    {
        motor->CAN_Manage_Object = &FDCAN2_Manage_Object;
    }
    else if (hfdcan->Instance == FDCAN3)
    {
        motor->CAN_Manage_Object = &FDCAN3_Manage_Object;
    }
    else
    {
        motor->CAN_Manage_Object = NULL;
    }

    if (motor_id < 1U)
    {
        motor_id = 1U;
    }
    else if (motor_id > 63U)
    {
        motor_id = 63U;
    }

    if (torque_max < 0.0f)
    {
        torque_max = -torque_max;
    }
    if (torque_max > 32.767f)
    {
        torque_max = 32.767f;
    }

    motor->FDCAN_Handler = hfdcan;
    motor->Motor_ID = motor_id;
    memset(motor->CAN_Tx_Data, 0, sizeof(motor->CAN_Tx_Data));
    motor->Torque_Max = torque_max;
    motor->Seq = 0U;

    motor->Flag = 0U;
    motor->Pre_Flag = 0U;

    motor->Rx_Position = 0;
    motor->Rx_Omega = 0;
    motor->Rx_Torque = 0;

    motor->Rx_Device_State = YH_JM_State_Running;
    motor->Rx_Fault_Code = 0U;
    motor->Rx_Vbus = 0U;
    motor->Rx_Temperature = 0;
    motor->Rx_Warning = 0U;
    motor->Rx_Protocol_Mode = YH_JM_Mode_Motion;
    motor->Rx_Inner_Loop = YH_JM_Inner_Loop_Current;

    motor->Rx_Id_mA = 0;
    motor->Rx_Iq_mA = 0;
    motor->Rx_Iq_Ref_mA = 0;
    motor->Rx_Vq_Raw = 0;

    motor->Ack_Cmd = 0U;
    motor->Ack_Seq = 0U;
    motor->Ack_Result = 0U;
    motor->Board_ID = 0U;
    motor->Device_Caps = 0U;
    motor->FW_Major = 0U;
    motor->FW_Minor = 0U;

    motor->JM_Motor_Status = Motor_Status_Disable;
    motor->Now_Angle = 0.0f;
    motor->Now_Omega = 0.0f;
    motor->Now_Torque = 0.0f;
    motor->Now_Vbus = 0.0f;
    motor->Now_Temperature = 0.0f;
    motor->Now_Id = 0.0f;
    motor->Now_Iq = 0.0f;
    motor->Now_Iq_Ref = 0.0f;
    motor->Now_Vq = 0.0f;

    motor->Control_Method = control_method;
    motor->Protocol_Mode = YH_JM_Mode_Motion;
    motor->Use_Internal_Loop = 0U;

    motor->Target_Angle = 0.0f;
    motor->Target_Omega = 0.0f;
    motor->Target_Torque = 0.0f;
    motor->Max_Omega = 10.0f;
    motor->Motion_Kp = 0.0f;
    motor->Motion_Kd = 0.0f;
    motor->Out = 0.0f;
}

/**
 * @brief 将 YHorizon-JM 实时控制数据打包并发送到 CAN 总线
 *
 * - Use_Internal_Loop == 0 (默认): 按 Motion 模式发送纯前馈力矩 motor->Out (N*m)，
 *   由 MCU 侧 PID_Angle / PID_Omega 完成闭环。
 * - Use_Internal_Loop == 1: 按 motor->Protocol_Mode 发送电机内部 Motion / Velocity / Position 帧。
 *
 * @param motor Struct_YHorizon_Motor_JM 结构体指针
 * @return HAL_StatusTypeDef CAN 发送状态
 */
HAL_StatusTypeDef YHorizon_JM_Output(Struct_YHorizon_Motor_JM *motor)
{
    FDCAN_HandleTypeDef *hfdcan = YH_JM_Get_Handle(motor);
    uint32_t can_id = YH_JM_CAN_ID_MOTION + motor->Motor_ID;

    if (hfdcan == NULL)
    {
        return HAL_ERROR;
    }

    memset(motor->CAN_Tx_Data, 0, sizeof(motor->CAN_Tx_Data));

    if (motor->Use_Internal_Loop == 0U)
    {
        float torque_cmd = motor->Out;
        MATH_CONSTRAIN(&torque_cmd, -motor->Torque_Max, motor->Torque_Max);

        /* 纯力矩输出: Motion 模式 (需提前配置 Kp=0, Kd=0), 仅下发 TorqueFF */
        can_id = YH_JM_CAN_ID_MOTION + motor->Motor_ID;
        YH_JM_Put_I32_LE(&motor->CAN_Tx_Data[0], 0);
        YH_JM_Put_I16_LE(&motor->CAN_Tx_Data[4], 0);
        YH_JM_Put_I16_LE(&motor->CAN_Tx_Data[6], YH_JM_Clamp_I16(torque_cmd / YH_JM_TORQUE_LSB));
    }
    else
    {
        switch (motor->Protocol_Mode)
        {
            case YH_JM_Mode_Motion:
                {
                    float torque_ff = motor->Target_Torque;
                    MATH_CONSTRAIN(&torque_ff, -motor->Torque_Max, motor->Torque_Max);

                    can_id = YH_JM_CAN_ID_MOTION + motor->Motor_ID;
                    YH_JM_Put_I32_LE(&motor->CAN_Tx_Data[0],
                                     YH_JM_Round_To_I32(motor->Target_Angle / YH_JM_POS_LSB));
                    YH_JM_Put_I16_LE(&motor->CAN_Tx_Data[4],
                                     YH_JM_Clamp_I16(motor->Target_Omega / YH_JM_VEL_LSB));
                    YH_JM_Put_I16_LE(&motor->CAN_Tx_Data[6],
                                     YH_JM_Clamp_I16(torque_ff / YH_JM_TORQUE_LSB));
                }
                break;

            case YH_JM_Mode_Velocity:
                {
                    /* Byte4~7 必须为 0，否则固件丢弃 */
                    can_id = YH_JM_CAN_ID_VELOCITY + motor->Motor_ID;
                    YH_JM_Put_I32_LE(&motor->CAN_Tx_Data[0],
                                     YH_JM_Round_To_I32(motor->Target_Omega / YH_JM_VEL_LSB));
                }
                break;

            case YH_JM_Mode_Position:
                {
                    float max_omega = MATH_ABS(motor->Max_Omega);
                    if (max_omega > 3276.7f)
                    {
                        max_omega = 3276.7f;
                    }

                    can_id = YH_JM_CAN_ID_POSITION + motor->Motor_ID;
                    YH_JM_Put_I32_LE(&motor->CAN_Tx_Data[0],
                                     YH_JM_Round_To_I32(motor->Target_Angle / YH_JM_POS_LSB));
                    YH_JM_Put_U32_LE(&motor->CAN_Tx_Data[4],
                                     (uint32_t)YH_JM_Round_To_I32(max_omega / YH_JM_VEL_LSB));
                }
                break;

            default:
                return HAL_ERROR;
        }
    }

    return FDCAN_Send_Data(hfdcan, can_id, FDCAN_STANDARD_ID, motor->CAN_Tx_Data);
}

/* ==================== 协议管理与配置接口 ==================== */

/**
 * @brief 将电机配置为 MCU 侧串级 PID 所需的纯力矩输入模式 (Motion 模式且 Kp=0, Kd=0)
 *
 * @note 固件 1.6 上电后无需发送 ENABLE，收到匹配的实时指令即恢复输出。
 * @param motor Struct_YHorizon_Motor_JM 结构体指针
 * @return HAL_StatusTypeDef
 */
HAL_StatusTypeDef YHorizon_JM_Config_Torque_Mode(Struct_YHorizon_Motor_JM *motor)
{
    HAL_StatusTypeDef status;

    if (motor == NULL)
    {
        return HAL_ERROR;
    }

    motor->Use_Internal_Loop = 0U;
    motor->Protocol_Mode = YH_JM_Mode_Motion;
    motor->Motion_Kp = 0.0f;
    motor->Motion_Kd = 0.0f;

    status = YHorizon_JM_Set_Protocol_Mode(motor, YH_JM_Mode_Motion);
    if (status != HAL_OK)
    {
        return status;
    }
    return YHorizon_JM_Send_Gains(motor, YH_JM_Mode_Motion, 0.0f, 0.0f, 0.0f);
}

/**
 * @brief 将电机配置为内部 MIT 运控模式并写入 Kp / Kd
 *
 * @note 固件 1.6 的 Motion Kp/Kd 仅保存在 RAM，每次上电为 0，启动前需重新调用。
 * @param motor Struct_YHorizon_Motor_JM 结构体指针
 * @param kp 位置刚度, N*m/rad
 * @param kd 速度阻尼, N*m*s/rad
 * @return HAL_StatusTypeDef
 */
HAL_StatusTypeDef YHorizon_JM_Config_Motion_Mode(Struct_YHorizon_Motor_JM *motor, float kp, float kd)
{
    HAL_StatusTypeDef status;

    if (motor == NULL)
    {
        return HAL_ERROR;
    }

    motor->Use_Internal_Loop = 1U;
    motor->Protocol_Mode = YH_JM_Mode_Motion;
    motor->Motion_Kp = kp;
    motor->Motion_Kd = kd;

    status = YHorizon_JM_Set_Protocol_Mode(motor, YH_JM_Mode_Motion);
    if (status != HAL_OK)
    {
        return status;
    }
    return YHorizon_JM_Send_Gains(motor, YH_JM_Mode_Motion, kp, 0.0f, kd);
}

/**
 * @brief 发送 SET_CONTROL_MODE (0x06) 切换电机内部协议控制模式
 *
 * @note 切换模式后电机会先关桥、清积分并清除保持目标，直到收到新模式的实时帧。
 */
HAL_StatusTypeDef YHorizon_JM_Set_Protocol_Mode(Struct_YHorizon_Motor_JM *motor, Enum_YH_JM_Protocol_Mode mode)
{
    if (motor == NULL)
    {
        return HAL_ERROR;
    }
    motor->Protocol_Mode = mode;
    return YH_JM_Send_Mgmt(motor, YH_JM_Cmd_Set_Control_Mode, (uint8_t)mode);
}

/**
 * @brief 发送 Control Gains (0x180 + ID) 写入对应模式的 RAM 增益
 *
 * @param motor Struct_YHorizon_Motor_JM 结构体指针
 * @param mode 目标参数组 (Motion / Velocity / Position)
 * @param kp 比例增益
 * @param ki 积分增益 (Motion 模式强制填 0)
 * @param kd 微分增益 (Velocity 模式强制填 0)
 * @return HAL_StatusTypeDef
 */
HAL_StatusTypeDef YHorizon_JM_Send_Gains(Struct_YHorizon_Motor_JM *motor, Enum_YH_JM_Protocol_Mode mode,
                                         float kp, float ki, float kd)
{
    FDCAN_HandleTypeDef *hfdcan = YH_JM_Get_Handle(motor);
    uint8_t tx_data[8] = {0};
    uint16_t kp_raw = 0U;
    uint16_t ki_raw = 0U;
    uint16_t kd_raw = 0U;

    if (hfdcan == NULL)
    {
        return HAL_ERROR;
    }

    switch (mode)
    {
        case YH_JM_Mode_Motion:
            kp_raw = YH_JM_Clamp_U16(kp / YH_JM_KP_MOTION_LSB);
            ki_raw = 0U;
            kd_raw = YH_JM_Clamp_U16(kd / YH_JM_KD_MOTION_LSB);
            motor->Motion_Kp = (float)kp_raw * YH_JM_KP_MOTION_LSB;
            motor->Motion_Kd = (float)kd_raw * YH_JM_KD_MOTION_LSB;
            break;

        case YH_JM_Mode_Velocity:
            kp_raw = YH_JM_Clamp_U16(kp / YH_JM_KP_VEL_LSB);
            ki_raw = YH_JM_Clamp_U16(ki / YH_JM_KI_VEL_LSB);
            kd_raw = 0U;
            break;

        case YH_JM_Mode_Position:
            kp_raw = YH_JM_Clamp_U16(kp / YH_JM_KP_POS_LSB);
            ki_raw = YH_JM_Clamp_U16(ki / YH_JM_KI_POS_LSB);
            kd_raw = YH_JM_Clamp_U16(kd / YH_JM_KD_POS_LSB);
            break;

        default:
            return HAL_ERROR;
    }

    tx_data[0] = (uint8_t)mode;
    tx_data[1] = YH_JM_Next_Seq(motor);
    YH_JM_Put_U16_LE(&tx_data[2], kp_raw);
    YH_JM_Put_U16_LE(&tx_data[4], ki_raw);
    YH_JM_Put_U16_LE(&tx_data[6], kd_raw);

    return FDCAN_Send_Data(hfdcan, YH_JM_CAN_ID_GAINS + motor->Motor_ID, FDCAN_STANDARD_ID, tx_data);
}

/**
 * @brief 向单台电机发送 DISABLE (0x02) 关桥停机
 *
 * @note 固件缓存最后一次 (Command, Sequence) 应答。连发两次不同 Sequence 可避免
 *       MCU 复位重连时首帧 Sequence 命中旧缓存导致未真正关桥（与官方 SDK 策略一致）。
 */
HAL_StatusTypeDef YHorizon_JM_Disable(Struct_YHorizon_Motor_JM *motor)
{
    HAL_StatusTypeDef status;

    if (motor == NULL)
    {
        return HAL_ERROR;
    }

    motor->Out = 0.0f;
    status = YH_JM_Send_Mgmt(motor, YH_JM_Cmd_Disable, 0U);
    if (status != HAL_OK)
    {
        return status;
    }
    return YH_JM_Send_Mgmt(motor, YH_JM_Cmd_Disable, 0U);
}

/**
 * @brief 向整条 CAN 总线广播停止命令 (CAN ID = 0x200, 不回 ACK)
 */
HAL_StatusTypeDef YHorizon_JM_Broadcast_Disable(FDCAN_HandleTypeDef *hfdcan)
{
    uint8_t tx_data[8] = {YH_JM_Cmd_Disable, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

    if (hfdcan == NULL)
    {
        return HAL_ERROR;
    }
    return FDCAN_Send_Data(hfdcan, YH_JM_CAN_ID_MGMT, FDCAN_STANDARD_ID, tx_data);
}

/**
 * @brief 将当前输出轴位置置零并写入 Flash (SET_ZERO 0x03)
 */
HAL_StatusTypeDef YHorizon_JM_Set_Zero(Struct_YHorizon_Motor_JM *motor)
{
    return YH_JM_Send_Mgmt(motor, YH_JM_Cmd_Set_Zero, 0U);
}

/**
 * @brief 清除电机故障闩锁 (CLEAR_FAULT 0x04)
 */
HAL_StatusTypeDef YHorizon_JM_Clear_Fault(Struct_YHorizon_Motor_JM *motor)
{
    return YH_JM_Send_Mgmt(motor, YH_JM_Cmd_Clear_Fault, 0U);
}

/**
 * @brief 切换电压/电流内环 (SET_INNER_LOOP 0x0A, 仅 RAM 生效)
 */
HAL_StatusTypeDef YHorizon_JM_Set_Inner_Loop(Struct_YHorizon_Motor_JM *motor, Enum_YH_JM_Inner_Loop inner_loop)
{
    return YH_JM_Send_Mgmt(motor, YH_JM_Cmd_Set_Inner_Loop, (uint8_t)inner_loop);
}

/**
 * @brief 保存当前速度/位置环增益到 Flash (SAVE_USER_PARAMS 0x08)
 */
HAL_StatusTypeDef YHorizon_JM_Save_User_Params(Struct_YHorizon_Motor_JM *motor)
{
    return YH_JM_Send_Mgmt(motor, YH_JM_Cmd_Save_User_Params, 0U);
}

/**
 * @brief 查询板卡号、能力位和固件版本 (GET_DEVICE_INFO 0x09)
 */
HAL_StatusTypeDef YHorizon_JM_Request_Device_Info(Struct_YHorizon_Motor_JM *motor)
{
    return YH_JM_Send_Mgmt(motor, YH_JM_Cmd_Get_Device_Info, 0U);
}

/**
 * @brief 查询状态帧 (GET_STATUS 0x10, 应答在 0x380 + ID)
 */
HAL_StatusTypeDef YHorizon_JM_Request_Status(Struct_YHorizon_Motor_JM *motor)
{
    return YH_JM_Send_Mgmt(motor, YH_JM_Cmd_Get_Status, 0U);
}

/**
 * @brief 主动请求一帧运动反馈 (GET_FEEDBACK 0x11, 应答在 0x300 + ID, 不会合桥输出)
 */
HAL_StatusTypeDef YHorizon_JM_Request_Feedback(Struct_YHorizon_Motor_JM *motor)
{
    return YH_JM_Send_Mgmt(motor, YH_JM_Cmd_Get_Feedback, 0U);
}

/**
 * @brief 查询实测电流 (GET_CURRENT_STATE 0x23, 应答在 0x400 + ID)
 */
HAL_StatusTypeDef YHorizon_JM_Request_Current_State(Struct_YHorizon_Motor_JM *motor)
{
    return YH_JM_Send_Mgmt(motor, YH_JM_Cmd_Get_Current_State, 0U);
}

/* ==================== 参数获取接口 (Getter) ==================== */

float YHorizon_JM_Get_Torque_Max(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Torque_Max;
}

Enum_Motor_Status YHorizon_JM_Get_CAN_Motor_Status(Struct_YHorizon_Motor_JM *motor)
{
    return motor->JM_Motor_Status;
}

float YHorizon_JM_Get_Now_Angle(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Now_Angle;
}

float YHorizon_JM_Get_Now_Omega(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Now_Omega;
}

float YHorizon_JM_Get_Now_Torque(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Now_Torque;
}

float YHorizon_JM_Get_Now_Temperature(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Now_Temperature;
}

float YHorizon_JM_Get_Now_Vbus(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Now_Vbus;
}

float YHorizon_JM_Get_Now_Iq(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Now_Iq;
}

uint16_t YHorizon_JM_Get_Fault_Code(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Rx_Fault_Code;
}

Enum_Control_Method YHorizon_JM_Get_Control_Method(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Control_Method;
}

float YHorizon_JM_Get_Target_Angle(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Target_Angle;
}

float YHorizon_JM_Get_Target_Omega(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Target_Omega;
}

float YHorizon_JM_Get_Target_Torque(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Target_Torque;
}

float YHorizon_JM_Get_Out(Struct_YHorizon_Motor_JM *motor)
{
    return motor->Out;
}

/* ==================== 参数设置接口 (Setter) ==================== */

void YHorizon_JM_Set_Control_Method(Struct_YHorizon_Motor_JM *motor, Enum_Control_Method control_method)
{
    motor->Control_Method = control_method;
}

void YHorizon_JM_Set_Use_Internal_Loop(Struct_YHorizon_Motor_JM *motor, uint8_t enable)
{
    motor->Use_Internal_Loop = (enable != 0U) ? 1U : 0U;
}

void YHorizon_JM_Set_Target_Angle(Struct_YHorizon_Motor_JM *motor, float target_angle)
{
    motor->Target_Angle = target_angle;
}

void YHorizon_JM_Set_Target_Omega(Struct_YHorizon_Motor_JM *motor, float target_omega)
{
    motor->Target_Omega = target_omega;
}

void YHorizon_JM_Set_Target_Torque(Struct_YHorizon_Motor_JM *motor, float target_torque)
{
    motor->Target_Torque = target_torque;
}

void YHorizon_JM_Set_Max_Omega(Struct_YHorizon_Motor_JM *motor, float max_omega)
{
    motor->Max_Omega = MATH_ABS(max_omega);
}

void YHorizon_JM_Set_Out(Struct_YHorizon_Motor_JM *motor, float out)
{
    motor->Out = out;
}

/* ==================== CAN 接收与定时器回调接口 ==================== */

/**
 * @brief YHorizon-JM 电机 CAN 接收完成回调函数，按标准帧 ID 分发解析反馈、状态、ACK 及电流帧
 *
 * @param motor Struct_YHorizon_Motor_JM 结构体指针
 * @param can_id 接收到的 11 位标准帧 ID
 * @param Rx_Data 接收到的 8 字节 CAN 数据
 */
void YHorizon_JM_CAN_RxCpltCallback(Struct_YHorizon_Motor_JM *motor, uint32_t can_id, const uint8_t *Rx_Data)
{
    uint32_t base_id;

    if (motor == NULL || Rx_Data == NULL)
    {
        return;
    }

    /* 校验该帧是否属于当前节点 */
    if ((can_id & 0x3FU) != motor->Motor_ID)
    {
        return;
    }

    base_id = can_id & ~0x3FU;
    switch (base_id)
    {
        case YH_JM_CAN_ID_FEEDBACK:
            {
                motor->Flag++;
                motor->Rx_Position = YH_JM_Get_I32_LE(&Rx_Data[0]);
                motor->Rx_Omega    = YH_JM_Get_I16_LE(&Rx_Data[4]);
                motor->Rx_Torque   = YH_JM_Get_I16_LE(&Rx_Data[6]);

                motor->Now_Angle  = (float)motor->Rx_Position * YH_JM_POS_LSB;
                motor->Now_Omega  = (float)motor->Rx_Omega * YH_JM_VEL_LSB;
                motor->Now_Torque = (float)motor->Rx_Torque * YH_JM_TORQUE_LSB;
            }
            break;

        case YH_JM_CAN_ID_STATUS:
            {
                motor->Flag++;
                motor->Rx_Device_State  = Rx_Data[0];
                motor->Rx_Fault_Code    = YH_JM_Get_U16_LE(&Rx_Data[1]);
                motor->Rx_Vbus          = YH_JM_Get_U16_LE(&Rx_Data[3]);
                motor->Rx_Temperature   = YH_JM_Get_I16_LE(&Rx_Data[5]);
                motor->Rx_Warning       = Rx_Data[7] & 0x1FU;
                motor->Rx_Protocol_Mode = (Rx_Data[7] >> 5) & 0x03U;
                motor->Rx_Inner_Loop    = (Rx_Data[7] >> 7) & 0x01U;

                motor->Now_Vbus        = (float)motor->Rx_Vbus * YH_JM_VBUS_LSB;
                motor->Now_Temperature = (float)motor->Rx_Temperature * YH_JM_TEMP_LSB;
            }
            break;

        case YH_JM_CAN_ID_ACK:
            {
                motor->Flag++;
                motor->Ack_Cmd         = Rx_Data[0];
                motor->Ack_Seq         = Rx_Data[1];
                motor->Ack_Result      = Rx_Data[2];
                motor->Rx_Device_State = Rx_Data[3];

                if (motor->Ack_Cmd == YH_JM_Cmd_Get_Device_Info && motor->Ack_Result == 0U)
                {
                    motor->Board_ID    = Rx_Data[4];
                    motor->Device_Caps = Rx_Data[5];
                    motor->FW_Major    = Rx_Data[6];
                    motor->FW_Minor    = Rx_Data[7];
                }
                else
                {
                    motor->Rx_Fault_Code = YH_JM_Get_U16_LE(&Rx_Data[4]);
                }
            }
            break;

        case YH_JM_CAN_ID_CURRENT:
            {
                motor->Flag++;
                motor->Rx_Id_mA     = YH_JM_Get_I16_LE(&Rx_Data[0]);
                motor->Rx_Iq_mA     = YH_JM_Get_I16_LE(&Rx_Data[2]);
                motor->Rx_Iq_Ref_mA = YH_JM_Get_I16_LE(&Rx_Data[4]);
                motor->Rx_Vq_Raw    = YH_JM_Get_I16_LE(&Rx_Data[6]);

                motor->Now_Id     = (float)motor->Rx_Id_mA * YH_JM_CURRENT_LSB;
                motor->Now_Iq     = (float)motor->Rx_Iq_mA * YH_JM_CURRENT_LSB;
                motor->Now_Iq_Ref = (float)motor->Rx_Iq_Ref_mA * YH_JM_CURRENT_LSB;
                motor->Now_Vq     = (float)motor->Rx_Vq_Raw * YH_JM_VQ_LSB;
            }
            break;

        default:
            break;
    }
}

/**
 * @brief YHorizon-JM 电机存活检测回调函数
 *
 * 与 M3508 不同，YHorizon-JM 属于问答式上报（不主动周期广播 0x300），
 * 因此离线时会主动发送一次 GET_FEEDBACK (0x11，不合桥) 用于探测上线。
 *
 * @param motor Struct_YHorizon_Motor_JM 结构体指针
 */
void YHorizon_JM_TIM_Alive_PeriodElapsedCallback(Struct_YHorizon_Motor_JM *motor)
{
    if (motor == NULL)
    {
        return;
    }

    if (motor->Flag == motor->Pre_Flag)
    {
        /* 电机断开连接或尚未上线 */
        motor->JM_Motor_Status = Motor_Status_Disable;
        PID_Set_I_Error(&motor->PID_Angle, 0.0f);
        PID_Set_I_Error(&motor->PID_Omega, 0.0f);
        /* 发送不合桥的反馈查询，用于上电握手及掉线重连探测 */
        YHorizon_JM_Request_Feedback(motor);
    }
    else
    {
        /* 电机保持连接 */
        motor->JM_Motor_Status = Motor_Status_Enable;
    }
    motor->Pre_Flag = motor->Flag;
}

/**
 * @brief YHorizon-JM 电机周期 PID 控制回调函数
 *
 * - 当电机离线或固件报错 (FAULT) 时清零积分，不发送驱动帧（防误合桥）。
 * - 当 Use_Internal_Loop == 0 (默认)：与 M3508 相同，按 Control_Method 计算 MCU 侧串级 PID，
 *   将结果力矩 (N*m) 经 Motion TorqueFF 下发。
 * - 当 Use_Internal_Loop == 1：直接通过 YHorizon_JM_Output 下发电机内部闭环目标。
 *
 * @param motor Struct_YHorizon_Motor_JM 结构体指针
 */
void YHorizon_JM_TIM_PID_PeriodElapsedCallback(Struct_YHorizon_Motor_JM *motor)
{
    if (motor == NULL)
    {
        return;
    }

    if (motor->JM_Motor_Status != Motor_Status_Enable ||
        motor->Rx_Device_State == YH_JM_State_Fault ||
        motor->Rx_Fault_Code != 0U)
    {
        YHorizon_JM_Set_Out(motor, 0.0f);
        PID_Set_I_Error(&motor->PID_Angle, 0.0f);
        PID_Set_I_Error(&motor->PID_Omega, 0.0f);
        return;
    }

    if (motor->Use_Internal_Loop != 0U)
    {
        YHorizon_JM_Output(motor);
        return;
    }

    switch (motor->Control_Method)
    {
        case Control_Method_OPENLOOP:
            {
                /* 开环直接输出 motor->Out (N*m) */
            }
            break;

        case Control_Method_TORQUE:
            {
                YHorizon_JM_Set_Out(motor, motor->Target_Torque);
            }
            break;

        case Control_Method_OMEGA:
            {
                PID_Set_Target(&motor->PID_Omega, motor->Target_Omega);
                PID_Set_Now(&motor->PID_Omega, motor->Now_Omega);
                PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Omega);
                YHorizon_JM_Set_Out(motor, PID_Get_Out(&motor->PID_Omega));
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
                YHorizon_JM_Set_Out(motor, PID_Get_Out(&motor->PID_Omega));
            }
            break;

        default:
            {
                YHorizon_JM_Set_Out(motor, 0.0f);
            }
            break;
    }

    YHorizon_JM_Output(motor);
}
