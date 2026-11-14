/**
 * @file drv_can.h
 * @brief STM32G4 标准帧、扩展帧及电机分组收发接口。
 * @author YLING
 * @date 2026/11/11
 *
 * 定义总线管理对象、接收回调、电机标识和控制方式。
 * 提供通信初始化、数据发送、电机发送槽分配及周期发送接口。
 */

#ifndef DRV_CAN_H
#define DRV_CAN_H

#include <stdbool.h>

#include "stm32g4xx_hal.h"
#include "drv_math.h"

#define RPM_TO_RADPS (2.0f * PI / 60.0f)

//浮点数与无符号整数转换联合体
typedef union
{
    float f;
    uint32_t u;
    uint8_t b[4];
}Float_Uint_TypeDef;

/**
 * @brief 电机状态枚举类型
 *
 */
typedef enum
{
    Motor_Status_Disable = 0,
    Motor_Status_Enable
}Enum_Motor_Status;

/**
 * @brief RM电机ID枚举类型
 * @attention M3508:201~206, M2006:207~208, GM6020:209~20B, 也可根据需求重新定义
 *
 */
typedef enum
{
    RM_Motor_ID_UNDEFINED = 0,
    RM_Motor_ID_0x201,
    RM_Motor_ID_0x202,
    RM_Motor_ID_0x203,
    RM_Motor_ID_0x204,
    RM_Motor_ID_0x205,
    RM_Motor_ID_0x206,
    RM_Motor_ID_0x207,
    RM_Motor_ID_0x208,
    RM_Motor_ID_0x209,
    RM_Motor_ID_0x20A,
    RM_Motor_ID_0x20B
}Enum_RM_Motor_ID;

/**
 * @brief 灵足时代电机ID枚举类型
 * @attention RS05（Yaw轴）：0x11， RS05（Pitch轴）：0x12，也可根据需求重新定义
 *
 */
typedef enum
{
    RS05_Motor_ID_UNDEFINED = 0,
    RS05_Motor_ID_0x11,
    RS05_Motor_ID_0x12
}Enum_RS05_Motor_ID;

//RS05电机协议
typedef enum
{
    RS05_PROTOCOL_PRIVATE, // 私有协议 (29位扩展帧)
    RS05_PROTOCOL_CANOPEN, // CANOPEN协议
    RS05_PROTOCOL_MIT      // MIT协议 (11位标准帧)
}Motor_Protocol;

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
    //主机CANID
    uint8_t Master_CAN_ID;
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
} RS05_Motor_Manage_Object;

/**
 * @brief RM电机的ID分配情况(由于RM的电机是一个CAN帧控制4个电机)
 *
 */
typedef enum
{
    RM_Motor_ID_Status_FREE = 0,
    RM_Motor_ID_Status_ALLOCATED
} Enum_RM_Motor_ID_Allocated_Status;

/**
 * @brief RM电机控制方式
 *
 */
typedef enum
{
    Control_Method_OPENLOOP = 0,
    Control_Method_VOLTAGE,
    Control_Method_CURRENT,
    Control_Method_TORQUE,
    Control_Method_OMEGA,
    Control_Method_ANGLE
} Enum_Control_Method;

/**
 * @brief CAN接收的信息结构体
 *
 */
typedef struct
{
    FDCAN_RxHeaderTypeDef Header;
    uint8_t Rx_Data[8];
} Struct_FDCAN_Rx_Buffer;

/**
 * @brief FDCAN通信接收回调函数数据类型
 *
 */
typedef void (*FDCAN_Call_Back)(Struct_FDCAN_Rx_Buffer *);

/**
 * @brief FDCAN通信处理结构体
 *
 */
typedef struct
{
    FDCAN_HandleTypeDef *FDCAN_Handler;
    Struct_FDCAN_Rx_Buffer Rx_Buffer;
    FDCAN_Call_Back Callback_Function;
}Struct_FDCAN_Manage_Object;

//extern FDCAN_HandleTypeDef hfacan1;
extern FDCAN_HandleTypeDef hfacan2;
extern FDCAN_HandleTypeDef hfacan3;

extern Struct_FDCAN_Manage_Object FDCAN1_Manage_Object;
extern Struct_FDCAN_Manage_Object FDCAN2_Manage_Object;
extern Struct_FDCAN_Manage_Object FDCAN3_Manage_Object;

uint8_t *Allocate_Tx_Data(FDCAN_HandleTypeDef *hcan, Enum_RM_Motor_ID Motor_ID);
void CAN_Init(FDCAN_HandleTypeDef *hcan, FDCAN_Call_Back Callback_Function);
void FDCAN_Filter_Mask_Config(FDCAN_HandleTypeDef *hfdcan, uint32_t filter_index, uint32_t filter_config,
                               uint32_t Filter_ID, uint32_t Mask_ID);

/**
 * @brief 发送 8 字节经典 CAN 标准帧或扩展帧。
 * @param hfdcan 已初始化并启动的 FDCAN 句柄。
 * @param ID 标准帧范围 0~0x7FF，扩展帧范围 0~0x1FFFFFFF。
 * @param IdType FDCAN_STANDARD_ID 或 FDCAN_EXTENDED_ID。
 * @param Data 指向至少 8 字节数据的缓冲区。
 * @return HAL_OK 表示成功加入发送队列，其他值表示失败。
 */
HAL_StatusTypeDef FDCAN_Send_Data(FDCAN_HandleTypeDef *hfdcan,
                                  uint32_t ID,
                                  uint32_t IdType,
                                  const uint8_t *Data);
void TIM_FDCAN_PeriodElapsedCallback(void);

#endif
