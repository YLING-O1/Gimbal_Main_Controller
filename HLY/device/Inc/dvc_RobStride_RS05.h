//
// Created by YLING on 2026/12/4.
//

#ifndef GIMBAL_MAIN_CONTROLLER_DVC_ROBSTRIDE_RS05_H
#define GIMBAL_MAIN_CONTROLLER_DVC_ROBSTRIDE_RS05_H

#include <stdint.h>
#include "alg_PID.h"
#include "drv_can.h"

#define BIT28_BIT24(x) (((uint32_t)(x) & 0x1F000000) >> 24)
#define BIT23_BIT8(x)  (((uint32_t)(x) & 0xFFFF00) >> 8)
#define BIT15_BIT8(x)  (((uint32_t)(x) & 0xFF00) >> 8)
#define BIT7_BIT0(x)   ((uint32_t)(x) & 0xFF)

#define RS05_ID_MODE_STATE(x) (((uint32_t)(x) >> 22) & 0x03U) /* 0:Reset 1:Cali 2:Motor(已使能) */
#define RS05_ID_FAULT_BITS(x) (((uint32_t)(x) >> 16) & 0x3FU) /* 故障码 */

typedef enum
{
    Private_Protocol = 0,
    Canopen_Protocol = 1,
    MIT_Protocol     = 2
} Enum_RS05_Protocol;

typedef enum
{
    Private_Motion_Control_Mode = 0,
    Private_PP_Mode             = 1,
    Private_Speed_Mode          = 2,
    Private_Current_Mode        = 3,
    Private_Stop_Mode           = 4,
    Private_CSP_Mode            = 5
} Enum_RS05_Run_Mode;

typedef struct
{
    Struct_PID PID_Angle;
    Struct_PID PID_Omega;

    Struct_FDCAN_Manage_Object *CAN_Manage_Object;
    Enum_Control_Method Control_Method;

    uint8_t  motor_id;
    uint8_t  host_id;

    //电机状态的标志位
    uint32_t Flag;
    //电机上一次状态的标志位
    uint32_t Pre_Flag;
    //电调反馈的电机机械角度
    uint16_t Rx_Encoder;
    //电调反馈的电机转速
    uint16_t Rx_Omega;
    //电调反馈的电机扭矩
    uint16_t Rx_Torque;
    //电调反馈的电机当前温度
    uint16_t Rx_Temperature;
    //上一次电机的编码器值
    uint16_t Pre_Encoder;
    //是否已收到第一帧编码器反馈
    uint8_t Encoder_Initialized;

    Enum_Motor_Status Motor_Status;
    float    Now_Angle;
    float    Now_Omega;
    float    Now_Torque;
    float    Now_Temperature;

    float    Target_Angle;
    float    Target_Omega;
    float    Target_Torque;
    float    Out;

    volatile uint8_t  mode_state;            /* 反馈帧 Bit23..22，2 表示已使能运行 */
    volatile uint8_t  fault_bits;            /* 反馈帧 Bit21..16，故障位 */
    uint16_t recover_tick_ms;                /* TIM6 内部恢复状态机计数（ms） */

    uint8_t  run_mode;       /**< 0x7005 RW 运行模式，0 运控，1 位置(PP)，2 速度，3 电流，5 位置(CSP) */
    float    iq_ref;         /**< 0x7006 RW 电流模式 Iq 指令，-16～16 A */
    float    spd_ref;        /**< 0x700A RW 速度模式转速指令，-33～33 rad/s */
    float    limit_torque;   /**< 0x700B RW 转矩上限，0～14 N·m */

    // float    cur_kp;         /**< 0x7010 RW 电流环比例增益，默认 0.17 */
    // float    cur_ki;         /**< 0x7011 RW 电流环积分增益，默认 0.012 */
    // float    cur_filt_gain;  /**< 0x7014 RW 电流滤波系数，0～1.0，默认 0.1 */
    // float    loc_ref;        /**< 0x7016 RW 位置模式角度指令，单位 rad */
    // float    limit_spd;      /**< 0x7017 RW CSP 位置模式速度上限，0～33 rad/s */
    // float    limit_cur;      /**< 0x7018 RW 速度模式和位置模式的电流上限，0～16 A */

    float    mechPos;        /**< 0x7019 R  负载端计圈机械角度，单位 rad */
    float    iqf;            /**< 0x701A R  滤波后的 Iq 电流，-16～16 A */
    float    mechVel;        /**< 0x701B R  负载端转速，-33～33 rad/s */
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

HAL_StatusTypeDef Private_RobStride_RS05_Enable(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor);

HAL_StatusTypeDef Private_RobStride_RS05_Disable(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor);

HAL_StatusTypeDef Private_RobStride_RS05_Single_Parameter_Write(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor,
    uint16_t index,
    float value);

HAL_StatusTypeDef Private_RobStride_RS05_Set_Mode(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor,
    uint16_t index,
    uint32_t value);

void RobStride_RS05_Init(
    FDCAN_HandleTypeDef *hfdcan,
    Struct_RobStride_Motor_RS05 *motor,
    uint8_t id1,
    uint8_t id2);

void RobStride_RS05_Output(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor, float value);

float RobStride_RS05_Get_Now_Angle(Struct_RobStride_Motor_RS05 *motor);
float RobStride_RS05_Get_Now_Omega(Struct_RobStride_Motor_RS05 *motor);
float RobStride_RS05_Get_Now_Torque(Struct_RobStride_Motor_RS05 *motor);
uint8_t RobStride_RS05_Get_Now_Temperature(Struct_RobStride_Motor_RS05 *motor);
Enum_Control_Method RobStride_RS05_Get_Control_Method(Struct_RobStride_Motor_RS05 *motor);
float RobStride_RS05_Get_Target_Angle(Struct_RobStride_Motor_RS05 *motor);
float RobStride_RS05_Get_Target_Omega(Struct_RobStride_Motor_RS05 *motor);
float RobStride_RS05_Get_Target_Torque(Struct_RobStride_Motor_RS05 *motor);
float RobStride_RS05_Get_Out(Struct_RobStride_Motor_RS05 *motor);

void RobStride_RS05_Set_Control_Method(Struct_RobStride_Motor_RS05 *motor, Enum_Control_Method control_method);
void RobStride_RS05_Set_Target_Angle(Struct_RobStride_Motor_RS05 *motor, float target_angle);
void RobStride_RS05_Set_Target_Omega(Struct_RobStride_Motor_RS05 *motor, float target_omega);
void RobStride_RS05_Set_Target_Torque(Struct_RobStride_Motor_RS05 *motor, float target_torque);
void RobStride_RS05_Set_Out(Struct_RobStride_Motor_RS05 *motor, float out);

void RobStride_RS05_CAN_RxCpltCallback(Struct_RobStride_Motor_RS05 *motor, uint32_t can_id, uint8_t *Rx_Data);
void RobStride_RS05_TIM_Alive_PeriodElapsedCallback(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor);
void RobStride_RS05_TIM_PID_PeriodElapsedCallback(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor);
uint8_t RobStride_RS05_TIM_Ensure_Ready(FDCAN_HandleTypeDef *hfdcan, Struct_RobStride_Motor_RS05 *motor);

#endif //GIMBAL_MAIN_CONTROLLER_DVC_ROBSTRIDE_RS05_H
