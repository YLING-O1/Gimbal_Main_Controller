/**
 * @file dvc_RobStride_RS05.h
 * @brief RobStride RS05 电机的通信、反馈与控制接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 定义扩展帧字段、运行模式、反馈状态和双环 PID 对象，声明参数写入、在线检测及恢复接口。
 * 角度使用 rad，角速度使用 rad/s，电流参考值使用 A。
 */

#ifndef GIMBAL_MAIN_CONTROLLER_DVC_ROBSTRIDE_RS05_H
#define GIMBAL_MAIN_CONTROLLER_DVC_ROBSTRIDE_RS05_H

#include <stdint.h>
#include <string.h>

#include "alg_PID.h"
#include "drv_can.h"

#define BIT28_BIT24(x) (((uint32_t)(x) & 0x1F000000) >> 24)
#define BIT23_BIT8(x)  (((uint32_t)(x) & 0xFFFF00) >> 8)
#define BIT15_BIT8(x)  (((uint32_t)(x) & 0xFF00) >> 8)
#define BIT7_BIT0(x)   ((uint32_t)(x) & 0xFF)

#define RS05_ID_MODE_STATE(x) (((uint32_t)(x) >> 22) & 0x03U) /* 0:Reset 1:Cali 2:Motor(已使能) */
#define RS05_ID_FAULT_BITS(x) (((uint32_t)(x) >> 16) & 0x3FU) /* 故障码 */

/**
 * @brief RS05 通信协议标识。
 *
 * 用于区分协议类型，当前 RS05 参数写入和反馈处理使用私有协议扩展帧。
 */
typedef enum
{
    Private_Protocol = 0,  /**< RS05 私有通信协议。 */
    Canopen_Protocol = 1,  /**< CANopen 通信协议。 */
    MIT_Protocol     = 2   /**< MIT 控制协议。 */
} Enum_RS05_Protocol;

/**
 * @brief RS05 私有协议的运行模式编号。
 *
 * 运行模式对应电机参数 0x7005，与主控侧 Control_Method 选择的计算分支分开记录。
 */
typedef enum
{
    Private_Motion_Control_Mode = 0,  /**< 运控模式。 */
    Private_PP_Mode             = 1,  /**< 轮廓位置控制模式（PP）。 */
    Private_Speed_Mode          = 2,  /**< 速度控制模式。 */
    Private_Current_Mode        = 3,  /**< 电流控制模式，当前云台初始化时请求此模式。 */
    Private_Stop_Mode           = 4,  /**< 停止模式。 */
    Private_CSP_Mode            = 5   /**< 周期同步位置模式（CSP）。 */
} Enum_RS05_Run_Mode;

/**
 * @brief RS05 的通信参数、反馈、控制目标与恢复状态。
 *
 * 接收回调从扩展帧标识符提取运行状态和故障位，从数据区换算角度、角速度、扭矩和温度。
 * 参数字段保留对应的寄存器编号，实际写入由参数发送接口完成。
 */
typedef struct
{
    Struct_PID PID_Angle;                           /**< 角度环 PID，输出速度环的目标角速度。 */
    Struct_PID PID_Omega;                           /**< 速度环 PID，输出电流参考值。 */

    Struct_FDCAN_Manage_Object *CAN_Manage_Object;  /**< 电机所在 FDCAN 总线的管理对象。 */
    Enum_Control_Method Control_Method;             /**< 主控侧执行周期计算时选择的控制方式。 */

    uint8_t  motor_id;                              /**< 私有协议中用于标识目标电机的节点 ID。 */
    uint8_t  host_id;                               /**< 私有协议中用于标识主控的节点 ID。 */

    uint32_t Flag;                                  /**< 已接收的电机反馈帧累计计数。 */
    uint32_t Pre_Flag;                              /**< 上一次在线检测保存的反馈计数。 */
    uint16_t Rx_Encoder;                            /**< 反馈帧中的 16 位机械角编码。 */
    uint16_t Rx_Omega;                              /**< 反馈帧中的 16 位角速度编码。 */
    uint16_t Rx_Torque;                             /**< 反馈帧中的 16 位扭矩编码。 */
    uint16_t Rx_Temperature;                        /**< 温度原始计数，每计数对应 0.1 ℃。 */
    uint16_t Pre_Encoder;                           /**< 上一次机械角编码，首次接收时同步为当前值。 */
    uint8_t Encoder_Initialized;                    /**< 非零表示已收到首帧编码器反馈。 */

    Enum_Motor_Status Motor_Status;                 /**< 根据反馈接收情况更新的通信在线状态。 */
    float    Now_Angle;                             /**< 当前反馈帧解码的机械角（rad）。 */
    float    Now_Omega;                             /**< 当前反馈帧解码的角速度（rad/s）。 */
    float    Now_Torque;                            /**< 反馈扭矩按 1.06 系数修正后的值（N·m）。 */
    float    Now_Temperature;                       /**< 当前电机温度（℃），保留小数。 */

    float    Target_Angle;                          /**< 角度环目标机械角（rad）。 */
    float    Target_Omega;                          /**< 速度环参考值（rad/s），当前扭矩分支也直接将此字段作为电流指令。 */
    float    Target_Torque;                         /**< 本地扭矩目标缓存，当前周期控制的扭矩分支未读取此字段。 */
    float    Out;                                   /**< 本地输出缓存，直接发送电流指令时不会自动更新。 */

    volatile uint8_t  mode_state;                   /**< 反馈标识符第 23 至 22 位，值为 2 表示已使能运行。 */
    volatile uint8_t  fault_bits;                   /**< 反馈标识符第 21 至 16 位组成的故障标志。 */
    uint16_t recover_tick_ms;                       /**< 恢复流程的调用计数，按 1 ms 调度时表示经过的毫秒数。 */

    uint8_t  run_mode;                              /**< 0x7005 可读写运行模式，取值见 Enum_RS05_Run_Mode。 */
    float    iq_ref;                                /**< 0x7006 可读写 Iq 电流指令，范围为 −16 至 16 A。 */
    float    spd_ref;                               /**< 0x700A 可读写速度指令，范围为 −33 至 33 rad/s。 */
    float    limit_torque;                          /**< 0x700B 可读写扭矩上限，范围为 0 至 14 N·m。 */

    // float    cur_kp;         /**< 0x7010 RW 电流环比例增益，默认 0.17 */
    // float    cur_ki;         /**< 0x7011 RW 电流环积分增益，默认 0.012 */
    // float    cur_filt_gain;  /**< 0x7014 RW 电流滤波系数，0～1.0，默认 0.1 */
    // float    loc_ref;        /**< 0x7016 RW 位置模式角度指令，单位 rad */
    // float    limit_spd;      /**< 0x7017 RW CSP 位置模式速度上限，0～33 rad/s */
    // float    limit_cur;      /**< 0x7018 RW 速度模式和位置模式的电流上限，0～16 A */

    float    mechPos;                               /**< 0x7019 只读负载端计圈机械角（rad）。 */
    uint8_t  mechPos_valid;                         /**< 非零表示已收到有效的 0x7019 反馈。 */
    float    iqf;                                   /**< 0x701A 只读滤波后 Iq 电流，范围为 −16 至 16 A。 */
    float    mechVel;                               /**< 0x701B 只读负载端角速度，范围为 −33 至 33 rad/s。 */
    // float    VBUS;           /**< 0x701C R  母线电压，单位 V */
    //
    // float    loc_kp;         /**< 0x701E RW 位置环比例增益，默认 40 */
    // float    spd_kp;         /**< 0x701F RW 速度环比例增益，默认 6 */
    // float    spd_ki;         /**< 0x7020 RW 速度环积分增益，默认 0.02 */
    // float    spd_filt_gain;  /**< 0x7021 RW 速度滤波系数，默认 0.1 */
    // float    acc_rad;        /**< 0x7022 RW 速度模式加速度，默认 20 rad/s² */
    // float    vel_max;        /**< 0x7024 RW PP 位置模式速度，默认 10 rad/s */
    // float    acc_set;        /**< 0x7025 RW PP 位置模式加速度，默认 10 rad/s² */
    //
    // uint16_t EPScan_time;    /**< 0x7026 RW 上报周期，1 对应 10 ms，每加 1 延长 5 ms，默认 1 */
    // uint32_t canTimeout;     /**< 0x7028 RW CAN 超时阈值，20000 对应 1 s，默认 0 */
    // uint8_t  zero_sta;       /**< 0x7029 RW 零点标志，0 对应 0～2π，1 对应 -π～π，默认 0 */
    // float    add_offset;     /**< 0x702B RW 零位偏置，默认 0 */
    // uint8_t  alveolous_open; /**< 0x702C RW 齿槽补偿开关，默认 0 */
    // uint8_t  iq_test;        /**< 0x702D RW 电机初始化校准开关，默认 0 */
    // float    dcc_set;        /**< 0x702E RW PP 位置模式减速度，常态不启用，默认 10 rad/s² */
} Struct_RobStride_Motor_RS05;

/**
 * @brief 发送 RS05 使能请求。
 *
 * 用主机 ID 和电机 ID 组装类型为 0x03 的扩展帧，返回发送入队状态。实际使能状态由反馈帧确认。
 */
HAL_StatusTypeDef Private_RobStride_RS05_Enable(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 发送 RS05 停机请求。
 *
 * 发送类型为 0x04、数据区全零的扩展帧，返回底层发送接口的状态。
 */
HAL_StatusTypeDef Private_RobStride_RS05_Disable(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 写入 RS05 的单个浮点参数。
 *
 * 以小端顺序打包 16 位索引和浮点数的 32 位位模式，使用 0x12 扩展帧发送。
 */
HAL_StatusTypeDef Private_RobStride_RS05_Single_Parameter_Write(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor,
    uint16_t index,
    float value);

HAL_StatusTypeDef Private_RobStride_RS05_Single_Parameter_Read(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor,
    uint16_t index);

/**
 * @brief 向 RS05 写入整数形式的模式参数。
 *
 * 按小端顺序写入索引和 32 位整数。选择运行模式时使用索引 0x7005。
 */
HAL_StatusTypeDef Private_RobStride_RS05_Set_Mode(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor,
    uint16_t index,
    uint32_t value);

/**
 * @brief 初始化 RS05 通信与反馈状态。
 *
 * id1 为主机 ID，id2 为电机 ID。绑定总线后复位反馈、控制目标、故障位和恢复计数。
 */
void RobStride_RS05_Init(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor,
    uint8_t id1,
    uint8_t id2);

/**
 * @brief 向 RS05 发送电流参考值。
 *
 * 以浮点数写入参数 0x7006，单位为 A。调用方应在发送前完成电流限幅。
 */
void RobStride_RS05_Output(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor, float value);

/**
 * @brief 读取 RS05 机械角。
 *
 * 返回最近一帧编码器读数线性换算的角度（rad），驱动未在此基础上累计圈数。
 */
float RobStride_RS05_Get_Now_Angle(Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 读取 RS05 角速度。
 *
 * 返回由 16 位反馈值映射到 −50 至 50 rad/s 的结果。
 */
float RobStride_RS05_Get_Now_Omega(Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 读取 RS05 扭矩反馈。
 *
 * 反馈原始值映射到 −5.5 至 5.5 后再乘以 1.06，返回已修正的数值。
 */
float RobStride_RS05_Get_Now_Torque(Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 读取 RS05 的整数温度。
 *
 * 接口按 uint8_t 返回摄氏温度，需要保留小数时可读取 Now_Temperature 字段。
 */
uint8_t RobStride_RS05_Get_Now_Temperature(Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 读取 RS05 的本地控制方式。
 *
 * 返回周期控制所选的计算分支，电机回传的运行状态另存于 mode_state。
 */
Enum_Control_Method RobStride_RS05_Get_Control_Method(Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 读取 RS05 的目标角度。
 *
 * 返回本地角度环保存的参考角（rad），与角度反馈使用同一基准。
 */
float RobStride_RS05_Get_Target_Angle(Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 读取 RS05 的目标角速度字段。
 *
 * 速度环使用 rad/s。角度模式会将角度环输出写入该字段。
 */
float RobStride_RS05_Get_Target_Omega(Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 读取 RS05 的目标扭矩字段。
 *
 * 返回本地缓存的 Target_Torque，当前周期控制的扭矩分支实际读取 Target_Omega。
 */
float RobStride_RS05_Get_Target_Torque(Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 读取 RS05 的本地输出缓存。
 *
 * 返回 Out 字段。直接调用电流发送接口不会把发送值写回该字段。
 */
float RobStride_RS05_Get_Out(Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 设置 RS05 的本地控制方式。
 *
 * 下次周期计算按该方式选择控制分支，电机运行模式需通过参数写入接口另外设置。
 */
void RobStride_RS05_Set_Control_Method(Struct_RobStride_Motor_RS05 *motor, Enum_Control_Method control_method);

/**
 * @brief 设置 RS05 角度环目标。
 *
 * 单位为 rad，角度模式下根据目标与反馈之差计算速度环参考值。
 */
void RobStride_RS05_Set_Target_Angle(Struct_RobStride_Motor_RS05 *motor, float target_angle);

/**
 * @brief 设置 RS05 的目标角速度字段。
 *
 * 速度模式将此值用作角速度参考（rad/s），角度模式会用外环计算结果覆盖它。
 */
void RobStride_RS05_Set_Target_Omega(Struct_RobStride_Motor_RS05 *motor, float target_omega);

/**
 * @brief 设置 RS05 的目标扭矩字段。
 *
 * 仅写入本地 Target_Torque，当前周期控制的扭矩分支未读取此字段。
 */
void RobStride_RS05_Set_Target_Torque(Struct_RobStride_Motor_RS05 *motor, float target_torque);

/**
 * @brief 更新 RS05 的本地输出缓存。
 *
 * 仅修改 Out 字段，向电机写入电流需调用 RobStride_RS05_Output。
 */
void RobStride_RS05_Set_Out(Struct_RobStride_Motor_RS05 *motor, float out);

/**
 * @brief 解析 RS05 扩展帧反馈。
 *
 * 从标识符提取运行状态和故障位，按大端顺序解码 8 字节数据并更新角度、角速度、扭矩及温度。
 */
void RobStride_RS05_CAN_RxCpltCallback(Struct_RobStride_Motor_RS05 *motor, uint32_t can_id, uint8_t *Rx_Data);

/**
 * @brief 根据 RS05 接收计数更新在线状态。
 *
 * 两次检测之间没有新反馈时清除运行状态，并将角度环与速度环积分误差置零。
 */
void RobStride_RS05_TIM_Alive_PeriodElapsedCallback(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 按 RS05 控制方式计算并发送电流指令。
 *
 * 角度模式串联角度环与速度环，速度模式直接使用速度环输出。
 * 当前扭矩分支将 Target_Omega 作为电流值传给输出接口，开环分支不发送指令。
 *
 * @param hfdcan 发送电流指令的 FDCAN 句柄。
 * @param motor 已初始化的 RS05 电机对象。
 */
void RobStride_RS05_TIM_PID_PeriodElapsedCallback(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor);

/**
 * @brief 检查 RS05 是否就绪并推进恢复流程。
 *
 * 在线且反馈状态为 2 时返回 1。否则复位两个 PID，分步请求电流模式、使能并发送零电流。
 * 恢复计数每次调用递增一次，按 1 ms 周期调度时每 200 ms 重试一轮。
 */
uint8_t RobStride_RS05_TIM_Ensure_Ready(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor);

void RobStride_RS05_Param_RxCpltCallback(Struct_RobStride_Motor_RS05 *motor, const uint8_t *Rx_Data);

#endif
