/**
 * @file dvc_RS05.h
 * @brief RS05 电机私有 CAN 与 MIT 协议的数据结构及控制接口。
 * @author YLING
 * @date 2026/11/15
 *
 * 定义电机管理对象、报文标识与参数，声明命令打包、反馈解析和运行控制接口。
 * 通信通过 drv_can 发送，调用方须配置电机及主机标识并选择匹配的协议接口。
 */

#ifndef GIMBAL_MAIN_CONTROLLER_DVC_RS05_H
#define GIMBAL_MAIN_CONTROLLER_DVC_RS05_H

#include "stm32g4xx_hal.h"
#include "drv_can.h"
#include "drv_math.h"

#define PI 3.14159265358979323846f

//RS05电机的29位ID包
//Bit28~bit24通信类型
#define CAN_ID_COMMUNICATION_TYPE(x) (((x) & 0x1F) << 24)
//bit23~8数据区域2
#define CAN_ID_DATA_AREA2(x) (((x) & 0xFFFF) << 8)
//bit7~0目标地址
#define CAN_ID_DESTINATION_ADDRESS(x) ((x) & 0xFF)

//获得电机反馈帧bit28~24和bit7~0的值
#define GET_CAN_REPLY_FRAME(x) (((x) & 0x1F000000) >> 24)

//RS05电机面向对象结构体
typedef struct
{
    //写参数（发送给电机的参数）———————————————————————————————————————————————————————————————————————————————————————————
    //私有协议：目标角度 [0~65535] 对应 (-4PI~4PI)；MIT协议:目标角度 [0~65535] 对应 (-12.57rad~12.57rad)
    float Target_Angle;
    //目标角速度 [0~65535] 对应 (-50rad/s~50rad/s)
    float Target_Omega;
    //发送的Kp [0~65535] 对应 (0.0~500.0)
    float Send_Kp;
    //发送的Kd [0~65535] 对应 (0.0~5.0)
    float Send_Kd;
    //MIT协议:目标扭矩 [0~65535] 对应 (-5.5Nm~5.5Nm)
    float Target_Torque;
    //主机发送用的 CAN ID
    uint8_t HOST_CAN_ID;
    //目标电机的 CAN ID
    uint8_t MOTOR_CAN_ID;
    //发送的数据帧的8字节数据包
    uint8_t CAN_Tx_Data[8];

    //读参数（电机反馈的参数）—————————————————————————————————————————————————————————————————————————————————————————————
    //当前角度 [0~65535] 对应 (-4PI~4PI)；MIT协议:当前角度 [0~65535] 对应 (-12.57rad~12.57rad)
    uint16_t Current_Angle;
    //当前角速度 [0~65535] 对应 (-50rad/s~50rad/s)；MIT协议:当前角速度 [0~4096] 对应 (-50rad/s~50rad/s)
    uint16_t Current_Omega;
    //私有协议：当前扭矩 [0~65535] 对应 (-5.5Nm~5.5Nm)；MIT协议:当前扭矩 [0~4096] 对应 (-5.5Nm~5.5Nm)
    uint16_t Current_Torque;
    //当前温度: 温度(摄氏度)用两个字节表示，高字节在先、低字节在后,发送或读取的温度数值是实际摄氏温度乘以 10 之后的值
    float Current_Temperature;
    //私有协议：当前电机CANID
    uint16_t Target_Motor_CAN_ID;
    //MIT协议:当前电机的CANID
    uint8_t Motor_CAN_ID;
    //主机CANID
    uint8_t Master_CAN_ID;

    //故障信息0无1有
    uint8_t Fault_Information;
    //电机堵转过载故障
    uint8_t Gridlock_Overload_Fault;
    //磁性编码故障
    uint8_t Magnetic_Coding_Fault;
    //过热
    uint8_t Overtemperature;
    //三相过流故障
    uint8_t Three_Phase_Overcurrent_Fault;
    //欠压故障,在通信类型21中占位2
    uint8_t Undervoltage_Fault;
    //模式状态，0为复位模式，1为校准模式，2为电机运行模式
    uint8_t Mode_Status;
    //是否成功读取主机ID，00成功，01失败
    uint8_t Master_ID_Is_Read;
    //参数数据，低字节在前，高字节在后
    uint32_t Parameter_Data;
    //故障值
    uint32_t Fault_Value;
    //位16，A相采样过流
    uint8_t A_Phase_Overcurrent_Sampling;
    //位14，电机失速过载算法保护
    uint8_t Motor_Stall_Overload_Algorithm_Protection;
    //位9，位置初始化错误
    uint8_t Position_Initialization_Fault;
    //位8，硬件识别故障
    uint8_t Hardware_Identification_Fault;
    //位7，编码器未校准
    uint8_t Encoder_Uncalibrated;
    //位5，C相采样过流
    uint8_t C_Phase_Overcurrent_Sampling;
    //位4，B相采样过流
    uint8_t B_Phase_Overcurrent_Sampling;
    //位3，过压故障
    uint8_t Overvoltage_Fault;
    //位1，驱动芯片故障
    uint8_t Driver_Chip_Fault;
    //位0，电机过热故障
    uint8_t Motor_Overtemperature_Fault;
    //警告值
    uint32_t Warning_Value;
    //位0，电机过温警告
    uint8_t Motor_Overtemperature_Warning;
    //参数表索引
    uint16_t Index;
    //参数数据
    uint32_t Parameter;
} Struct_RS05_Motor_Manage_Object;

/**
 * @brief RS05 单参数表，用于保存从电机回读的参数值
 */
typedef struct
{
    /* 可读写参数 */
    uint8_t run_mode;        ///< 0x7005 运行模式
    float iq_ref;            ///< 0x7006 q 轴电流目标，A
    float spd_ref;           ///< 0x700A 速度目标，rad/s
    float limit_torque;      ///< 0x700B 力矩限制，N·m
    float cur_kp;            ///< 0x7010 电流环比例增益
    float cur_ki;            ///< 0x7011 电流环积分增益
    float cur_filt_gain;     ///< 0x7014 电流滤波系数
    float loc_ref;           ///< 0x7016 位置目标，rad
    float limit_spd;         ///< 0x7017 CSP 模式速度限制，rad/s
    float limit_cur;         ///< 0x7018 速度和位置模式电流限制，A
    float loc_kp;            ///< 0x701E 位置环比例增益
    float spd_kp;            ///< 0x701F 速度环比例增益
    float spd_ki;            ///< 0x7020 速度环积分增益
    float spd_filt_gain;     ///< 0x7021 速度滤波系数
    float acc_rad;           ///< 0x7022 速度模式加速度，rad/s²
    float vel_max;           ///< 0x7024 PP 模式速度，rad/s
    float acc_set;           ///< 0x7025 PP 模式加速度，rad/s²
    uint16_t EPScan_time;    ///< 0x7026 主动上报周期编码
    uint32_t canTimeout;     ///< 0x7028 CAN 超时阈值编码
    uint8_t zero_sta;        ///< 0x7029 零点标志
    float add_offset;        ///< 0x702B 零位偏置
    float alveolous_open;    ///< 0x702C 齿槽补偿开关，手册类型为 float
    float iq_test;           ///< 0x702D 初始化校准开关，手册类型为 float
    float dcc_set;           ///< 0x702E PP 模式减速度，rad/s²

    /* 只读参数 */
    float mechPos;           ///< 0x7019 负载端计圈机械角度，rad
    float iqf;               ///< 0x701A 滤波后的实际 q 轴电流，A
    float mechVel;           ///< 0x701B 负载端角速度，rad/s
    float VBUS;              ///< 0x701C 母线电压，V
} Struct_RS05_Parameter;

//extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

void CAN_Tx_Data_Get_Device_ID_Packet(Struct_RS05_Motor_Manage_Object *motor);
void CAN_Tx_Data_Operation_Control_Packet(float Target_Angle, float Target_Omega, float Send_Kp, float Send_Kd,
                                          Struct_RS05_Motor_Manage_Object *motor);
void CAN_Tx_Data_Motor_Enable_Run_Packet(Struct_RS05_Motor_Manage_Object *motor);
void CAN_Tx_Data_Motor_Stop_Running_Packet(uint8_t mode, Struct_RS05_Motor_Manage_Object *motor);
void CAN_Tx_Data_Set_Motor_Mechanical_Zero_Packet(Struct_RS05_Motor_Manage_Object *motor);
void CAN_Tx_Data_Single_Parameter_Read_Packet(uint16_t index, Struct_RS05_Motor_Manage_Object *motor);
void CAN_Tx_Data_Single_Parameter_Write_Packet(uint16_t index, uint32_t parameter_data,
                                               Struct_RS05_Motor_Manage_Object *motor);
void CAN_Tx_Data_Motor_Data_Save_Packet(Struct_RS05_Motor_Manage_Object *motor);
void CAN_Tx_Data_Motor_Baud_Rate_Modification_Packet(uint8_t F_CMD, Struct_RS05_Motor_Manage_Object *motor);
void CAN_Tx_Data_Motor_Actively_Report_Packet(uint8_t F_CMD, Struct_RS05_Motor_Manage_Object *motor);
void CAN_Tx_Data_Motor_Protocol_Modification_Packet(uint8_t F_CMD, Struct_RS05_Motor_Manage_Object *motor);
void CAN_Tx_Data_Version_Number_Read_Packet(Struct_RS05_Motor_Manage_Object *motor);

uint32_t Get_Device_ID_ID(Struct_RS05_Motor_Manage_Object *motor);
uint32_t Operation_Control_ID(uint16_t Target_Torque, Struct_RS05_Motor_Manage_Object *motor);
uint32_t Motor_Enable_Run_ID(Struct_RS05_Motor_Manage_Object *motor);
uint32_t Motor_Stop_Running_ID(Struct_RS05_Motor_Manage_Object *motor);
uint32_t Set_Motor_Mechanical_Zero_ID(Struct_RS05_Motor_Manage_Object *motor);
uint32_t Set_Motor_CAN_ID_ID(uint8_t Preset_CAN_ID, Struct_RS05_Motor_Manage_Object *motor);
uint32_t Single_Parameter_Read_ID(Struct_RS05_Motor_Manage_Object *motor);
uint32_t Single_Parameter_Write_ID(Struct_RS05_Motor_Manage_Object *motor);
uint32_t Motor_Data_Save_ID(Struct_RS05_Motor_Manage_Object *motor);
uint32_t Motor_Baud_Rate_Modification_ID(Struct_RS05_Motor_Manage_Object *motor);
uint32_t Motor_Actively_Report_ID(Struct_RS05_Motor_Manage_Object *motor);
uint32_t Motor_Protocol_Modification_ID(Struct_RS05_Motor_Manage_Object *motor);
uint32_t Version_Number_Read_ID(Struct_RS05_Motor_Manage_Object *motor);

void CAN_RS05_Call_Back(Struct_FDCAN_Rx_Buffer* CAN_Rx_Buffer, Struct_RS05_Motor_Manage_Object* motor);

void RS05_Motor_Enable(FDCAN_HandleTypeDef *hfdcan, Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void Operation_Control_Mode(FDCAN_HandleTypeDef *hfdcan, float Target_Torque, float Target_Angle,
                            float Target_Omega, float Send_Kp, float Send_Kd,
                            Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_Mode(FDCAN_HandleTypeDef *hfdcan, uint8_t runmode, Struct_RS05_Motor_Manage_Object* motor);
void Set_iq_ref(FDCAN_HandleTypeDef *hfdcan, float iq_ref, Struct_RS05_Motor_Manage_Object* motor);
void Set_limit_cur(FDCAN_HandleTypeDef *hfdcan, float limit_cur, Struct_RS05_Motor_Manage_Object* motor);
void Set_acc_rad(FDCAN_HandleTypeDef *hfdcan, float acc_rad, Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_spd_ref(FDCAN_HandleTypeDef *hfdcan, float spd_ref, Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_limit_spd(FDCAN_HandleTypeDef *hfdcan, float limit_spd, Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_loc_ref(FDCAN_HandleTypeDef *hfdcan, float loc_ref, Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_vel_max(FDCAN_HandleTypeDef *hfdcan, float vel_max, Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_acc_set(FDCAN_HandleTypeDef *hfdcan, float acc_set, Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void RS05_Motor_Stop(FDCAN_HandleTypeDef *hfdcan, Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);

/*---------------------------------RS05的MIT模式---------------------------------*/

void MIT_CAN_Tx_Data_Enable_Motor_Operation_Packet(Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Stop_Motor_Operation_Packet(Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_MIT_Dynamic_Parameters_Packet(float Target_Angle, float Target_Omega,
                                                   float Send_Kp, float Send_Kd, float Target_Torque,
                                                   Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Set_Zero_Position_Packet(Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Clear_Errors_And_Read_Fault_Status_Packet(uint8_t F_CMD, Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Set_Operation_Mode_Packet(uint8_t F_CMD, Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Modify_Motor_CAN_ID_Packet(uint8_t F_CMD, Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Change_Communication_Protocol_Packet(uint8_t F_CMD, Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Modify_Host_CAN_ID_Packet(uint8_t F_CMD, Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Position_Mode_Control_Packet(float Target_Position, float Target_Speed,
                                                  Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Velocity_Mode_Control_Packet(float Target_Speed, float Current_Limit,
                                                  Struct_RS05_Motor_Manage_Object *RS05_Manage_Object );
void MIT_CAN_Tx_Data_Motor_Data_Save_Packet(Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Motor_Active_Report_Packet(uint8_t F_CMD, Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Motor_Parameter_Read_Packet(uint16_t index, Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Motor_Parameter_Write_Packet(uint16_t index, uint32_t parameter_data,
                                                  Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);


uint16_t MIT_Position_Mode_Calculate_ID(Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
uint16_t MIT_Velocity_Mode_Calculate_ID(Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
uint16_t MIT_Motor_Parameter_Read_Calculate_ID(Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);
uint16_t MIT_Motor_Parameter_Write_Calculate_ID(Struct_RS05_Motor_Manage_Object *RS05_Manage_Object);

void MIT_CAN_RS05_Call_Back(Struct_FDCAN_Rx_Buffer* CAN_Rx_Buffer, Struct_RS05_Motor_Manage_Object* MIT_RS05_Manage_Object);

// void MIT_Motion_Control_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Angle, float Target_Omega,
//                              float Send_Kp, float Send_Kd, float Target_Torque,
//                              Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
// void MIT_Velocity_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Speed, float Current_Limit,
//                        Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
// void MIT_Position_Mode_CSP(FDCAN_HandleTypeDef* hfdcan, float Target_Position, float Target_Speed,
//                            Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
// void MIT_Stop_Mode(FDCAN_HandleTypeDef* hfdcan, Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);

void MIT_RS05_Enable(FDCAN_HandleTypeDef* hfdcan, Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void MIT_Motion_Control_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Angle, float Target_Omega,
                             float Send_Kp, float Send_Kd, float Target_Torque,
                             Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void MIT_Stop(FDCAN_HandleTypeDef* hfdcan, Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void MIT_Set_Mode(FDCAN_HandleTypeDef* hfdcan, uint8_t mode, Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void MIT_Speed_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Speed, float Current_Limit,
                    Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);
void MIT_Position_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Position, float Target_Speed,
                       Struct_RS05_Motor_Manage_Object* RS05_Manage_Object);


float RS05_Get_Now_Angle(Struct_RS05_Motor_Manage_Object *motor);
float RS05_Get_Now_Omega(Struct_RS05_Motor_Manage_Object *motor);
float RS05_Get_Now_Torque(Struct_RS05_Motor_Manage_Object *motor);
float RS05_Get_Now_Temperature(Struct_RS05_Motor_Manage_Object *motor);

float MIT_RS05_Get_Now_Omega(Struct_RS05_Motor_Manage_Object *motor);
float MIT_RS05_Get_Now_Torque(Struct_RS05_Motor_Manage_Object *motor);

//用于主控PID时，即不使用电机内部PID环控制
void RS05_Set_Target_Angle(Struct_RS05_Motor_Manage_Object *motor, float target_angle);
void RS05_Set_Target_Omega(Struct_RS05_Motor_Manage_Object *motor, float target_omega);
void RS05_Set_Target_Torque(Struct_RS05_Motor_Manage_Object *motor, float target_torque);

#endif //GIMBAL_MAIN_CONTROLLER_DVC_RS05_H
