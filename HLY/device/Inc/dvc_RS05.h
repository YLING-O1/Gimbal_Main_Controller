//
// Created by YLING on 2026/11/14.
//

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

//extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

void CAN_Tx_Data_Get_Device_ID_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object);
void CAN_Tx_Data_Operation_Control_Packet(float Target_Angle, float Target_Omega, float Send_Kp, float Send_Kd,
                                          RS05_Motor_Manage_Object *RS05_Manage_Object);
void CAN_Tx_Data_Motor_Enable_Run_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object);
void CAN_Tx_Data_Motor_Stop_Running_Packet(uint8_t mode, RS05_Motor_Manage_Object *RS05_Manage_Object);
void CAN_Tx_Data_Set_Motor_Mechanical_Zero_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object);
void CAN_Tx_Data_Single_Parameter_Read_Packet(uint16_t index, RS05_Motor_Manage_Object *RS05_Manage_Object);
void CAN_Tx_Data_Single_Parameter_Write_Packet(uint16_t index, uint32_t parameter_data,
                                               RS05_Motor_Manage_Object *RS05_Manage_Object);
void CAN_Tx_Data_Motor_Data_Save_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object);
void CAN_Tx_Data_Motor_Baud_Rate_Modification_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object);
void CAN_Tx_Data_Motor_Actively_Report_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object);
void CAN_Tx_Data_Motor_Protocol_Modification_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object);
void CAN_Tx_Data_Version_Number_Read_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object);

uint32_t Get_Device_ID_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint32_t Operation_Control_ID(uint16_t Target_Torque, RS05_Motor_Manage_Object *RS05_Manage_Object);
uint32_t Motor_Enable_Run_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint32_t Motor_Stop_Running_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint32_t Set_Motor_Mechanical_Zero_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint32_t Set_Motor_CAN_ID_ID(uint8_t Preset_CAN_ID, RS05_Motor_Manage_Object *RS05_Manage_Object);
uint32_t Single_Parameter_Read_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint32_t Single_Parameter_Write_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint32_t Motor_Data_Save_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint32_t Motor_Baud_Rate_Modification_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint32_t Motor_Actively_Report_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint32_t Motor_Protocol_Modification_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint32_t Version_Number_Read_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);

void CAN_RS05_Call_Back(Struct_FDCAN_Rx_Buffer* CAN_Rx_Buffer, RS05_Motor_Manage_Object* RS05_Manage_Object);

void RS05_Motor_Enable(FDCAN_HandleTypeDef *hfdcan, RS05_Motor_Manage_Object* RS05_Manage_Object);
void Operation_Control_Mode(FDCAN_HandleTypeDef *hfdcan, float Target_Torque, float Target_Angle,
                            float Target_Omega, float Send_Kp, float Send_Kd,
                            RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_Mode(FDCAN_HandleTypeDef *hfdcan, uint8_t runmode, RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_iq_ref(FDCAN_HandleTypeDef *hfdcan, float iq_ref, RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_limit_cur(FDCAN_HandleTypeDef *hfdcan, float limit_cur, RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_acc_rad(FDCAN_HandleTypeDef *hfdcan, float acc_rad, RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_spd_ref(FDCAN_HandleTypeDef *hfdcan, float spd_ref, RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_limit_spd(FDCAN_HandleTypeDef *hfdcan, float limit_spd, RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_loc_ref(FDCAN_HandleTypeDef *hfdcan, float loc_ref, RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_vel_max(FDCAN_HandleTypeDef *hfdcan, float vel_max, RS05_Motor_Manage_Object* RS05_Manage_Object);
void Set_acc_set(FDCAN_HandleTypeDef *hfdcan, float acc_set, RS05_Motor_Manage_Object* RS05_Manage_Object);
void RS05_Motor_Stop(FDCAN_HandleTypeDef *hfdcan, RS05_Motor_Manage_Object* RS05_Manage_Object);

/*---------------------------------RS05的MIT模式---------------------------------*/

void MIT_CAN_Tx_Data_Enable_Motor_Operation_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Stop_Motor_Operation_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_MIT_Dynamic_Parameters_Packet(float Target_Angle, float Target_Omega,
                                                   float Send_Kp, float Send_Kd, float Target_Torque,
                                                   RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Set_Zero_Position_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Clear_Errors_And_Read_Fault_Status_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Set_Operation_Mode_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Modify_Motor_CAN_ID_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Change_Communication_Protocol_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Modify_Host_CAN_ID_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Position_Mode_Control_Packet(float Target_Position, float Target_Speed,
                                                  RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Velocity_Mode_Control_Packet(float Target_Speed, float Current_Limit,
                                                  RS05_Motor_Manage_Object *RS05_Manage_Object );
void MIT_CAN_Tx_Data_Motor_Data_Save_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Motor_Active_Report_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Motor_Parameter_Read_Packet(uint16_t index, RS05_Motor_Manage_Object *RS05_Manage_Object);
void MIT_CAN_Tx_Data_Motor_Parameter_Write_Packet(uint16_t index, uint32_t parameter_data,
                                                  RS05_Motor_Manage_Object *RS05_Manage_Object);


uint16_t MIT_Position_Mode_Calculate_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint16_t MIT_Velocity_Mode_Calculate_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint16_t MIT_Motor_Parameter_Read_Calculate_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);
uint16_t MIT_Motor_Parameter_Write_Calculate_ID(RS05_Motor_Manage_Object *RS05_Manage_Object);

void MIT_CAN_RS05_Call_Back(Struct_FDCAN_Rx_Buffer* CAN_Rx_Buffer, RS05_Motor_Manage_Object* MIT_RS05_Manage_Object);

// void MIT_Motion_Control_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Angle, float Target_Omega,
//                              float Send_Kp, float Send_Kd, float Target_Torque,
//                              RS05_Motor_Manage_Object* RS05_Manage_Object);
// void MIT_Velocity_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Speed, float Current_Limit,
//                        RS05_Motor_Manage_Object* RS05_Manage_Object);
// void MIT_Position_Mode_CSP(FDCAN_HandleTypeDef* hfdcan, float Target_Position, float Target_Speed,
//                            RS05_Motor_Manage_Object* RS05_Manage_Object);
// void MIT_Stop_Mode(FDCAN_HandleTypeDef* hfdcan, RS05_Motor_Manage_Object* RS05_Manage_Object);

void MIT_RS05_Enable(FDCAN_HandleTypeDef* hfdcan, RS05_Motor_Manage_Object* RS05_Manage_Object);
void MIT_Motion_Control_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Angle, float Target_Omega,
                             float Send_Kp, float Send_Kd, float Target_Torque,
                             RS05_Motor_Manage_Object* RS05_Manage_Object);
void MIT_Stop(FDCAN_HandleTypeDef* hfdcan, RS05_Motor_Manage_Object* RS05_Manage_Object);
void MIT_Set_Mode(FDCAN_HandleTypeDef* hfdcan, uint8_t mode, RS05_Motor_Manage_Object* RS05_Manage_Object);
void MIT_Speed_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Speed, float Current_Limit,
                    RS05_Motor_Manage_Object* RS05_Manage_Object);
void MIT_Position_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Position, float Target_Speed,
                       RS05_Motor_Manage_Object* RS05_Manage_Object);

#endif //GIMBAL_MAIN_CONTROLLER_DVC_RS05_H
