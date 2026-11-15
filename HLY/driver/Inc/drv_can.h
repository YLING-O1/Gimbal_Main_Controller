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

//extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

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
