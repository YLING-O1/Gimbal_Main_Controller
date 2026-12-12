/**
 * @file dvc_YHorizon_JM.h
 * @brief YHorizon-JM 关节电机 (Motor CAN Protocol V1.0 / 固件 1.6) 数据及控制接口。
 * @author YLING
 * @date 2026/12/11
 *
 * 仿照 DJI M3508 驱动结构，定义反馈、控制目标、设备状态与 MCU 侧 PID 状态。
 * 支持两种控制方式：
 * 1. MCU 侧串级 PID 输出力矩（Use_Internal_Loop = 0，默认，与 M3508/RS05 风格一致）；
 * 2. 电机内部闭环（Use_Internal_Loop = 1，直接下发 Motion/Velocity/Position 指令）。
 */

#ifndef MOTOR_YHORIZON_JM_H
#define MOTOR_YHORIZON_JM_H

#include "stm32g4xx_hal.h"
#include "drv_can.h"
#include "alg_PID.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== CAN ID 基址定义 (Classic CAN 2.0, 1 Mbps, 11-bit 标准帧) ==================== */
#define YH_JM_CAN_ID_MOTION             0x100U  /**< 主机 -> 电机: 运控模式指令 */
#define YH_JM_CAN_ID_VELOCITY           0x140U  /**< 主机 -> 电机: 速度模式指令 */
#define YH_JM_CAN_ID_GAINS              0x180U  /**< 主机 <-> 电机: 设置/读取控制增益 */
#define YH_JM_CAN_ID_POSITION           0x1C0U  /**< 主机 -> 电机: 位置模式指令 */
#define YH_JM_CAN_ID_MGMT               0x200U  /**< 主机 -> 电机: 管理命令 (0x200 节点0为广播停止) */
#define YH_JM_CAN_ID_ACK                0x280U  /**< 电机 -> 主机: 命令 ACK */
#define YH_JM_CAN_ID_FEEDBACK           0x300U  /**< 电机 -> 主机: 运动反馈 */
#define YH_JM_CAN_ID_STATUS             0x380U  /**< 电机 -> 主机: 状态应答 / 故障主动上报 */
#define YH_JM_CAN_ID_CALI               0x3C0U  /**< 电机 -> 主机: 校准上报 */
#define YH_JM_CAN_ID_CURRENT            0x400U  /**< 电机 -> 主机: 电流实测应答 */
#define YH_JM_CAN_ID_CURRENT_CFG        0x440U  /**< 电机 -> 主机: 电流配置应答 */

/* ==================== 协议缩放系数 (LSB, 输出轴) ==================== */
#define YH_JM_POS_LSB                   0.0001f /**< 位置分辨率: rad/LSB */
#define YH_JM_VEL_LSB                   0.1f    /**< 速度分辨率: (rad/s)/LSB */
#define YH_JM_TORQUE_LSB                0.001f  /**< 力矩分辨率: Nm/LSB */
#define YH_JM_KP_MOTION_LSB             0.01f   /**< 运控 Kp: (Nm/rad)/LSB */
#define YH_JM_KD_MOTION_LSB             0.001f  /**< 运控 Kd: (Nm·s/rad)/LSB */
#define YH_JM_KP_VEL_LSB                0.001f  /**< 速度环 Kp */
#define YH_JM_KI_VEL_LSB                0.001f  /**< 速度环 Ki */
#define YH_JM_KP_POS_LSB                0.01f   /**< 位置环 Kp */
#define YH_JM_KI_POS_LSB                0.001f  /**< 位置环 Ki */
#define YH_JM_KD_POS_LSB                0.001f  /**< 位置环 Kd */
#define YH_JM_VBUS_LSB                  0.01f   /**< 母线电压分辨率: V/LSB */
#define YH_JM_TEMP_LSB                  0.1f    /**< 温度分辨率: ℃/LSB */
#define YH_JM_CURRENT_LSB               0.001f  /**< 电流分辨率: A/LSB (原始单位 mA) */
#define YH_JM_VQ_LSB                    0.0001f /**< q 轴电压标幺值分辨率: pu/LSB */

/* ==================== 故障位定义 (Status Fault Code) ==================== */
#define YH_JM_FAULT_OVER_TEMP           (1U << 0)
#define YH_JM_FAULT_OVER_CURRENT        (1U << 1)
#define YH_JM_FAULT_OVER_VOLTAGE        (1U << 2)
#define YH_JM_FAULT_UNDER_VOLTAGE       (1U << 3)
#define YH_JM_FAULT_ENCODER             (1U << 4)
#define YH_JM_FAULT_STALL_OVERLOAD      (1U << 5)
#define YH_JM_FAULT_DRIVER              (1U << 6)
#define YH_JM_FAULT_POSITION_ERROR      (1U << 8)
#define YH_JM_FAULT_MOTOR_PHASE         (1U << 9)
#define YH_JM_FAULT_CALIBRATION         (1U << 10)
#define YH_JM_FAULT_CURRENT_SAMPLE      (1U << 11)

/* ==================== 警告位定义 (Status Byte7 bit0~4) ==================== */
#define YH_JM_WARN_TEMP                 (1U << 0) /**< 板温警告 */
#define YH_JM_WARN_ABS_POS_UNKNOWN      (1U << 4) /**< 上电游标定圈未建立 */

/**
 * @brief YHorizon-JM 电机内部协议控制模式
 */
typedef enum
{
    YH_JM_Mode_Motion   = 0x00, /**< 运控模式 (MIT: 位置/速度/前馈力矩) */
    YH_JM_Mode_Velocity = 0x01, /**< 电机内部速度模式 */
    YH_JM_Mode_Position = 0x02  /**< 电机内部位置模式 */
} Enum_YH_JM_Protocol_Mode;

/**
 * @brief YHorizon-JM 电机内环模式
 */
typedef enum
{
    YH_JM_Inner_Loop_Voltage = 0x00, /**< 电压内环 */
    YH_JM_Inner_Loop_Current = 0x01  /**< 电流内环 (固件 1.6 默认) */
} Enum_YH_JM_Inner_Loop;

/**
 * @brief YHorizon-JM 电机固件上报状态
 */
typedef enum
{
    YH_JM_State_Disabled    = 0x00,
    YH_JM_State_Ready       = 0x01,
    YH_JM_State_Running     = 0x02, /**< 固件 1.6 上电加载成功后默认状态 */
    YH_JM_State_Fault       = 0x03,
    YH_JM_State_Calibrating = 0x04
} Enum_YH_JM_Device_State;

/**
 * @brief YHorizon-JM 管理命令码 (CAN ID = 0x200 + Motor_ID)
 */
typedef enum
{
    YH_JM_Cmd_Disable           = 0x02, /**< 关桥并清除实时保持目标 */
    YH_JM_Cmd_Set_Zero          = 0x03, /**< 当前输出轴位置置零并写 Flash */
    YH_JM_Cmd_Clear_Fault       = 0x04, /**< 清除故障闩锁 */
    YH_JM_Cmd_Set_Control_Mode  = 0x06, /**< 切换外环协议模式 */
    YH_JM_Cmd_Set_Node_ID       = 0x07, /**< 修改节点 ID (1~63) 并复位 */
    YH_JM_Cmd_Save_User_Params  = 0x08, /**< 保存速度/位置增益到 Flash */
    YH_JM_Cmd_Get_Device_Info   = 0x09, /**< 查询板卡、能力位和固件版本 */
    YH_JM_Cmd_Set_Inner_Loop    = 0x0A, /**< 切换电压/电流内环 (仅 RAM) */
    YH_JM_Cmd_Get_Status        = 0x10, /**< 查询状态 (回 0x380+ID, 无 ACK) */
    YH_JM_Cmd_Get_Feedback      = 0x11, /**< 请求一帧运动反馈 (回 0x300+ID, 不合桥) */
    YH_JM_Cmd_Set_Gains_Ack     = 0x20, /**< 0x180 写增益的 ACK 命令码 */
    YH_JM_Cmd_Get_Gains         = 0x21, /**< 读取当前 RAM 增益 */
    YH_JM_Cmd_Get_Current_Cfg   = 0x22, /**< 读取电流配置页 */
    YH_JM_Cmd_Get_Current_State = 0x23  /**< 读取电流实测 (回 0x400+ID, 无 ACK) */
} Enum_YH_JM_Mgmt_Cmd;

/**
 * @brief YHorizon-JM 关节电机结构体
 */
typedef struct
{
    Struct_PID PID_Angle;
    Struct_PID PID_Omega;

    Struct_FDCAN_Manage_Object *CAN_Manage_Object;
    FDCAN_HandleTypeDef *FDCAN_Handler;
    // 电机节点 ID (1 ~ 63)
    uint8_t Motor_ID;
    // 发送数据缓冲区
    uint8_t CAN_Tx_Data[8];
    // 输出轴最大扭矩限幅 (N*m, 协议上限 ±32.767 N*m)
    float Torque_Max;
    // 管理命令自增序号
    uint8_t Seq;

    // 电机在线检测标志位
    uint32_t Flag;
    // 电机上一次在线检测标志位
    uint32_t Pre_Flag;

    // 运动反馈原始值 (0x300 + ID)
    int32_t Rx_Position;
    int16_t Rx_Omega;
    int16_t Rx_Torque;

    // 状态帧原始值 (0x380 + ID)
    uint8_t Rx_Device_State;
    uint16_t Rx_Fault_Code;
    uint16_t Rx_Vbus;
    int16_t Rx_Temperature;
    uint8_t Rx_Warning;
    uint8_t Rx_Protocol_Mode;
    uint8_t Rx_Inner_Loop;

    // 电流反馈原始值 (0x400 + ID)
    int16_t Rx_Id_mA;
    int16_t Rx_Iq_mA;
    int16_t Rx_Iq_Ref_mA;
    int16_t Rx_Vq_Raw;

    // 最近一次 ACK (0x280 + ID) 与设备信息
    uint8_t Ack_Cmd;
    uint8_t Ack_Seq;
    uint8_t Ack_Result;
    uint8_t Board_ID;
    uint8_t Device_Caps;
    uint8_t FW_Major;
    uint8_t FW_Minor;

    // 电机在线状态 (Enable / Disable)
    Enum_Motor_Status JM_Motor_Status;
    // 当前输出轴机械角度 (连续多圈, rad)
    float Now_Angle;
    // 当前输出轴角速度 (rad/s)
    float Now_Omega;
    // 当前输出轴指令力矩 (N*m)
    float Now_Torque;
    // 当前母线电压 (V)
    float Now_Vbus;
    // 当前板温 (℃)
    float Now_Temperature;
    // 当前实测 d/q 轴电流与参考电流 (A)
    float Now_Id;
    float Now_Iq;
    float Now_Iq_Ref;
    // 当前 q 轴归一化电压 (pu)
    float Now_Vq;

    // MCU 侧控制方式 (与 DJI M3508 统一)
    Enum_Control_Method Control_Method;
    // 电机内部协议模式 (默认 YH_JM_Mode_Motion)
    Enum_YH_JM_Protocol_Mode Protocol_Mode;
    // 0: 使用 MCU 侧 PID 计算输出力矩并经 Motion TorqueFF 下发; 1: 使用电机内部闭环
    uint8_t Use_Internal_Loop;

    // 控制目标与参数
    float Target_Angle;     /**< 目标角度, rad */
    float Target_Omega;     /**< 目标角速度, rad/s */
    float Target_Torque;    /**< 目标力矩 / 前馈力矩, N*m */
    float Max_Omega;        /**< 内部位置模式最大速度上限, rad/s */
    float Motion_Kp;        /**< 内部运控模式 Kp, N*m/rad */
    float Motion_Kd;        /**< 内部运控模式 Kd, N*m*s/rad */
    float Out;              /**< 最终输出力矩, N*m */
} Struct_YHorizon_Motor_JM;

/* ==================== 初始化与输出接口 ==================== */
void YHorizon_JM_Init(FDCAN_HandleTypeDef *hfdcan, Struct_YHorizon_Motor_JM *motor, uint8_t motor_id,
                      Enum_Control_Method control_method, float torque_max);
HAL_StatusTypeDef YHorizon_JM_Output(Struct_YHorizon_Motor_JM *motor);

/* ==================== 协议管理与配置接口 ==================== */
HAL_StatusTypeDef YHorizon_JM_Config_Torque_Mode(Struct_YHorizon_Motor_JM *motor);
HAL_StatusTypeDef YHorizon_JM_Config_Motion_Mode(Struct_YHorizon_Motor_JM *motor, float kp, float kd);
HAL_StatusTypeDef YHorizon_JM_Set_Protocol_Mode(Struct_YHorizon_Motor_JM *motor, Enum_YH_JM_Protocol_Mode mode);
HAL_StatusTypeDef YHorizon_JM_Send_Gains(Struct_YHorizon_Motor_JM *motor, Enum_YH_JM_Protocol_Mode mode,
                                         float kp, float ki, float kd);
HAL_StatusTypeDef YHorizon_JM_Disable(Struct_YHorizon_Motor_JM *motor);
HAL_StatusTypeDef YHorizon_JM_Broadcast_Disable(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef YHorizon_JM_Set_Zero(Struct_YHorizon_Motor_JM *motor);
HAL_StatusTypeDef YHorizon_JM_Clear_Fault(Struct_YHorizon_Motor_JM *motor);
HAL_StatusTypeDef YHorizon_JM_Set_Inner_Loop(Struct_YHorizon_Motor_JM *motor, Enum_YH_JM_Inner_Loop inner_loop);
HAL_StatusTypeDef YHorizon_JM_Save_User_Params(Struct_YHorizon_Motor_JM *motor);
HAL_StatusTypeDef YHorizon_JM_Request_Device_Info(Struct_YHorizon_Motor_JM *motor);
HAL_StatusTypeDef YHorizon_JM_Request_Status(Struct_YHorizon_Motor_JM *motor);
HAL_StatusTypeDef YHorizon_JM_Request_Feedback(Struct_YHorizon_Motor_JM *motor);
HAL_StatusTypeDef YHorizon_JM_Request_Current_State(Struct_YHorizon_Motor_JM *motor);

/* ==================== 参数获取接口 (Getter) ==================== */
float YHorizon_JM_Get_Torque_Max(Struct_YHorizon_Motor_JM *motor);
Enum_Motor_Status YHorizon_JM_Get_CAN_Motor_Status(Struct_YHorizon_Motor_JM *motor);
float YHorizon_JM_Get_Now_Angle(Struct_YHorizon_Motor_JM *motor);
float YHorizon_JM_Get_Now_Omega(Struct_YHorizon_Motor_JM *motor);
float YHorizon_JM_Get_Now_Torque(Struct_YHorizon_Motor_JM *motor);
float YHorizon_JM_Get_Now_Temperature(Struct_YHorizon_Motor_JM *motor);
float YHorizon_JM_Get_Now_Vbus(Struct_YHorizon_Motor_JM *motor);
float YHorizon_JM_Get_Now_Iq(Struct_YHorizon_Motor_JM *motor);
uint16_t YHorizon_JM_Get_Fault_Code(Struct_YHorizon_Motor_JM *motor);
Enum_Control_Method YHorizon_JM_Get_Control_Method(Struct_YHorizon_Motor_JM *motor);
float YHorizon_JM_Get_Target_Angle(Struct_YHorizon_Motor_JM *motor);
float YHorizon_JM_Get_Target_Omega(Struct_YHorizon_Motor_JM *motor);
float YHorizon_JM_Get_Target_Torque(Struct_YHorizon_Motor_JM *motor);
float YHorizon_JM_Get_Out(Struct_YHorizon_Motor_JM *motor);

/* ==================== 参数设置接口 (Setter) ==================== */
void YHorizon_JM_Set_Control_Method(Struct_YHorizon_Motor_JM *motor, Enum_Control_Method control_method);
void YHorizon_JM_Set_Use_Internal_Loop(Struct_YHorizon_Motor_JM *motor, uint8_t enable);
void YHorizon_JM_Set_Target_Angle(Struct_YHorizon_Motor_JM *motor, float target_angle);
void YHorizon_JM_Set_Target_Omega(Struct_YHorizon_Motor_JM *motor, float target_omega);
void YHorizon_JM_Set_Target_Torque(Struct_YHorizon_Motor_JM *motor, float target_torque);
void YHorizon_JM_Set_Max_Omega(Struct_YHorizon_Motor_JM *motor, float max_omega);
void YHorizon_JM_Set_Out(Struct_YHorizon_Motor_JM *motor, float out);

/* ==================== CAN 接收与定时器回调接口 ==================== */
void YHorizon_JM_CAN_RxCpltCallback(Struct_YHorizon_Motor_JM *motor, uint32_t can_id, const uint8_t *Rx_Data);
void YHorizon_JM_TIM_Alive_PeriodElapsedCallback(Struct_YHorizon_Motor_JM *motor);
void YHorizon_JM_TIM_PID_PeriodElapsedCallback(Struct_YHorizon_Motor_JM *motor);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_YHORIZON_JM_H
