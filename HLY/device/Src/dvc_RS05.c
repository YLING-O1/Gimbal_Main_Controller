/**
 * @file dvc_RS05.c
 * @brief RS05 电机私有 CAN 与 MIT 协议的命令打包和反馈解析实现。
 * @author YLING
 * @date 2026/11/15
 *
 * 构造控制与参数读写报文，经 drv_can 发送，并解析电机状态和物理量反馈。
 * 提供使能、停止、模式切换及位置、速度和力矩目标相关接口。
 */

#include "dvc_RS05.h"


//CAN发送缓冲区——————————————————————————————————————————————————————————————————————————————————————————————————————————
//通信类型0：获取设备ID的8字节数据包打包
void CAN_Tx_Data_Get_Device_ID_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0;
    RS05_Manage_Object->CAN_Tx_Data[6] = 0;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0;
}

//通信类型1：操作控制模式电机控制指令的8字节数据包打包
void CAN_Tx_Data_Operation_Control_Packet(float Target_Angle, float Target_Omega, float Send_Kp, float Send_Kd,
                                          RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    uint16_t angle_uint  = float_to_uint16 (Target_Angle, -4 * PI, 4 * PI, 16);
    uint16_t omega_uint  = float_to_uint16 (Target_Omega, -50.0, 50.0, 16);
    uint16_t kp_uint     = float_to_uint16 ( Send_Kp, 0.0, 500.0, 16);
    uint16_t kd_uint     = float_to_uint16 ( Send_Kd, 0.0, 5.0, 16);

    //大端模式
    RS05_Manage_Object->CAN_Tx_Data[0] = (angle_uint & 0xFF00) >> 8;
    RS05_Manage_Object->CAN_Tx_Data[1] = angle_uint & 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[2] = (omega_uint & 0xFF00) >> 8;
    RS05_Manage_Object->CAN_Tx_Data[3] = omega_uint & 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[4] = (kp_uint & 0xFF00) >> 8;
    RS05_Manage_Object->CAN_Tx_Data[5] = kp_uint & 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[6] = (kd_uint & 0xFF00) >> 8;
    RS05_Manage_Object->CAN_Tx_Data[7] = kd_uint & 0xFF;
}

//通信类型3：电机使能运行的8字节数据包打包
void CAN_Tx_Data_Motor_Enable_Run_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0;
    RS05_Manage_Object->CAN_Tx_Data[6] = 0;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0;
}

//通信类型4：电机停止运行的8字节数据包打包；字节0置0时正常停止，字节0置1时清除故障,mode置0或1
void CAN_Tx_Data_Motor_Stop_Running_Packet(uint8_t mode, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = mode;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0;
    RS05_Manage_Object->CAN_Tx_Data[6] = 0;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0;
}

//通信类型6：设置电机机械零位的8字节数据包打包
void CAN_Tx_Data_Set_Motor_Mechanical_Zero_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0x1;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0;
    RS05_Manage_Object->CAN_Tx_Data[6] = 0;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0;
}

//通信类型17：单参数读取的8字节数据包打包
void CAN_Tx_Data_Single_Parameter_Read_Packet(uint16_t index, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = index & 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = (index & 0xFF00) >> 8;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[6] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0x0;
}

//通信类型18：单参数写入（掉电丢失）的8字节数据包打包
void CAN_Tx_Data_Single_Parameter_Write_Packet(uint16_t index, uint32_t parameter_data,
                                               RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = index & 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = (index & 0xFF00) >> 8;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[4] = parameter_data & 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = (parameter_data & 0xFF00) >> 8;
    RS05_Manage_Object->CAN_Tx_Data[6] = (parameter_data & 0xFF0000) >> 16;
    RS05_Manage_Object->CAN_Tx_Data[7] = (parameter_data & 0xFF000000) >> 24;
}

//通信类型22：电机数据保存帧的8字节数据包打包
void CAN_Tx_Data_Motor_Data_Save_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0x01;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0x02;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0x03;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0x04;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0x05;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0x06;
    RS05_Manage_Object->CAN_Tx_Data[6] = 0x07;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0x08;
}

//通信类型23：电机波特率修改帧（重新上电生效）的8字节数据包打包,F_CMD中，01为1M，02为500K，03为250K，04为125K
void CAN_Tx_Data_Motor_Baud_Rate_Modification_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0x01;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0x02;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0x03;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0x04;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0x05;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0x06;
    RS05_Manage_Object->CAN_Tx_Data[6] = F_CMD;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0x0;
}

//通信类型24：电机主动报告帧的8字节数据包打包,F_CMD中，00为禁止主动报告（默认），01为启动主动报告，默认报告间隔为10ms
void CAN_Tx_Data_Motor_Actively_Report_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0x01;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0x02;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0x03;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0x04;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0x05;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0x06;
    RS05_Manage_Object->CAN_Tx_Data[6] = F_CMD;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0x0;
}

//通信类型25：电机协议修改帧（重新上电生效）的8字节数据包打包,F_CMD为电机协议类型，0为私有协议（默认），1为CANopen协议，2为MIT协议
void CAN_Tx_Data_Motor_Protocol_Modification_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0x01;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0x02;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0x03;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0x04;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0x05;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0x06;
    RS05_Manage_Object->CAN_Tx_Data[6] = F_CMD;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0x0;
}

//通信类型26：版本号读取帧的8字节数据包打包
void CAN_Tx_Data_Version_Number_Read_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0x00;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0xC4;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0;
    RS05_Manage_Object->CAN_Tx_Data[6] = 0;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0;
}

//发送数据帧29位标识符计算————————————————————————————————————————————————————————————————————————————————————————————————
//通信类型0：获取设备ID
uint32_t Get_Device_ID_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x0) | CAN_ID_DATA_AREA2(RS05_Manage_Object->HOST_CAN_ID & 0xFF) |
           CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//通信类型1：操作控制模式电机控制指令
uint32_t Operation_Control_ID(uint16_t Target_Torque, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x1) | CAN_ID_DATA_AREA2(Target_Torque) |
           CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//通信类型3：电机使能运行
uint32_t Motor_Enable_Run_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x3) | CAN_ID_DATA_AREA2(RS05_Manage_Object->HOST_CAN_ID & 0xFF) |
           CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//通信类型4：电机停止运行
uint32_t Motor_Stop_Running_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x4) | CAN_ID_DATA_AREA2(RS05_Manage_Object->HOST_CAN_ID & 0xFF) |
           CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//通信类型6：设置电机机械零位
uint32_t Set_Motor_Mechanical_Zero_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x6) | CAN_ID_DATA_AREA2(RS05_Manage_Object->HOST_CAN_ID & 0xFF) |
           CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//通信类型7：设置电机CANID
uint32_t Set_Motor_CAN_ID_ID(uint8_t Preset_CAN_ID, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x7) | CAN_ID_DATA_AREA2((RS05_Manage_Object->HOST_CAN_ID & 0xFF) |
           ((Preset_CAN_ID & 0xFF) << 8)) | CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//通信类型17：单参数读取
uint32_t Single_Parameter_Read_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x11) | CAN_ID_DATA_AREA2(RS05_Manage_Object->HOST_CAN_ID & 0xFF) |
           CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//通信类型18：单参数写入（掉电丢失）
uint32_t Single_Parameter_Write_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x12) | CAN_ID_DATA_AREA2(RS05_Manage_Object->HOST_CAN_ID & 0xFF) |
           CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//通信类型22：电机数据保存帧
uint32_t Motor_Data_Save_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x16) | CAN_ID_DATA_AREA2(RS05_Manage_Object->HOST_CAN_ID & 0xFF) |
           CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//通信类型23：电机波特率修改帧（重新上电生效）
uint32_t Motor_Baud_Rate_Modification_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x17) | CAN_ID_DATA_AREA2(RS05_Manage_Object->HOST_CAN_ID & 0xFF) |
           CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//通信类型24：电机主动报告帧
uint32_t Motor_Actively_Report_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x18) | CAN_ID_DATA_AREA2(RS05_Manage_Object->HOST_CAN_ID & 0xFF) |
           CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//通信类型25：电机协议修改帧（重新上电生效）
uint32_t Motor_Protocol_Modification_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x19) | CAN_ID_DATA_AREA2(RS05_Manage_Object->HOST_CAN_ID & 0xFF) |
           CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//通信类型26：版本号读取帧
uint32_t Version_Number_Read_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return CAN_ID_COMMUNICATION_TYPE(0x4) | CAN_ID_DATA_AREA2(RS05_Manage_Object->HOST_CAN_ID & 0xFF) |
           CAN_ID_DESTINATION_ADDRESS(RS05_Manage_Object->MOTOR_CAN_ID);
}

//RS05电机反馈帧解析
void CAN_RS05_Call_Back(Struct_FDCAN_Rx_Buffer* CAN_Rx_Buffer, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    //switch不支持任何形式的变量运算或指针寻址,switch-case语句的case标签必须是在编译时就能确定的整型常量
    switch (GET_CAN_REPLY_FRAME(CAN_Rx_Buffer->Header.Identifier))
    {
        //通信类型0：获取设备ID
        case (0x0):
        {
            RS05_Manage_Object->Target_Motor_CAN_ID = (CAN_Rx_Buffer->Header.Identifier & 0xFFFF00) >> 8;
            //8字节数据包为MCU的ID，暂时不做处理
        }
        break;
        //通信类型2：电机反馈数据
        case (0x2):
        {
            RS05_Manage_Object->Target_Motor_CAN_ID = (CAN_Rx_Buffer->Header.Identifier & 0xFF00) >> 8;
            RS05_Manage_Object->Fault_Information = (CAN_Rx_Buffer->Header.Identifier & 0x3F0000) >> 16;
            RS05_Manage_Object->Gridlock_Overload_Fault = (CAN_Rx_Buffer->Header.Identifier & 0x100000) >> 20;
            RS05_Manage_Object->Magnetic_Coding_Fault = (CAN_Rx_Buffer->Header.Identifier & 0x80000) >> 19;
            RS05_Manage_Object->Overtemperature = (CAN_Rx_Buffer->Header.Identifier & 0x40000) >> 18;
            RS05_Manage_Object->Three_Phase_Overcurrent_Fault = (CAN_Rx_Buffer->Header.Identifier & 0x20000) >> 17;
            RS05_Manage_Object->Undervoltage_Fault = (CAN_Rx_Buffer->Header.Identifier & 0x10000) >> 16;
            RS05_Manage_Object->Mode_Status = (CAN_Rx_Buffer->Header.Identifier & 0xC00000) >> 22;

            //8字节数据包解析
            RS05_Manage_Object->Current_Angle = (CAN_Rx_Buffer->Rx_Data[0] << 8 ) | CAN_Rx_Buffer->Rx_Data[1];
            RS05_Manage_Object->Current_Omega = (CAN_Rx_Buffer->Rx_Data[2] << 8 ) | CAN_Rx_Buffer->Rx_Data[3];
            RS05_Manage_Object->Current_Torque = (CAN_Rx_Buffer->Rx_Data[4] << 8 ) | CAN_Rx_Buffer->Rx_Data[5];
            RS05_Manage_Object->Current_Temperature = (float)((int16_t)((CAN_Rx_Buffer->Rx_Data[6] << 8 ) |
                                                      CAN_Rx_Buffer->Rx_Data[7])) / 10.0f;
        }
        break;
        //通信类型17：单参数读取
        case (0x11):
        {
            RS05_Manage_Object->Master_CAN_ID = (CAN_Rx_Buffer->Header.Identifier & 0xFF00) >> 8;
            RS05_Manage_Object->Master_ID_Is_Read = (CAN_Rx_Buffer->Header.Identifier & 0xFF0000) >> 16;

            RS05_Manage_Object->Parameter_Data = CAN_Rx_Buffer->Rx_Data[7] << 24 | CAN_Rx_Buffer->Rx_Data[6] << 16 |
                                                 CAN_Rx_Buffer->Rx_Data[5] << 8 | CAN_Rx_Buffer->Rx_Data[4];
        }
        break;
        //通信类型21：故障反馈帧
        case (0x15):
        {
            RS05_Manage_Object->Target_Motor_CAN_ID = (CAN_Rx_Buffer->Header.Identifier & 0xFF00) >> 8;

            RS05_Manage_Object->Fault_Value = CAN_Rx_Buffer->Rx_Data[3] << 24 | CAN_Rx_Buffer->Rx_Data[2] << 16 |
                                              CAN_Rx_Buffer->Rx_Data[1] << 8 | CAN_Rx_Buffer->Rx_Data[0];
            RS05_Manage_Object->A_Phase_Overcurrent_Sampling = CAN_Rx_Buffer->Rx_Data[2] & 0x1;
            RS05_Manage_Object->Motor_Stall_Overload_Algorithm_Protection = CAN_Rx_Buffer->Rx_Data[1] & 0x40;
            RS05_Manage_Object->Position_Initialization_Fault = CAN_Rx_Buffer->Rx_Data[1] & 0x2;
            RS05_Manage_Object->Hardware_Identification_Fault = CAN_Rx_Buffer->Rx_Data[1] & 0x1;
            RS05_Manage_Object->Encoder_Uncalibrated = CAN_Rx_Buffer->Rx_Data[0] & 0x80;
            RS05_Manage_Object->C_Phase_Overcurrent_Sampling = CAN_Rx_Buffer->Rx_Data[0] & 0x20;
            RS05_Manage_Object->B_Phase_Overcurrent_Sampling = CAN_Rx_Buffer->Rx_Data[0] & 0x10;
            RS05_Manage_Object->Overvoltage_Fault = CAN_Rx_Buffer->Rx_Data[0] & 0x08;
            RS05_Manage_Object->Undervoltage_Fault = CAN_Rx_Buffer->Rx_Data[0] & 0x04;
            RS05_Manage_Object->Driver_Chip_Fault = CAN_Rx_Buffer->Rx_Data[0] & 0x02;
            RS05_Manage_Object->Motor_Overtemperature_Fault = CAN_Rx_Buffer->Rx_Data[0] & 0x01;
            RS05_Manage_Object->Warning_Value = CAN_Rx_Buffer->Rx_Data[7] << 24 | CAN_Rx_Buffer->Rx_Data[6] << 16 |
                                                CAN_Rx_Buffer->Rx_Data[5] << 8 | CAN_Rx_Buffer->Rx_Data[4];
            RS05_Manage_Object->Motor_Overtemperature_Warning = CAN_Rx_Buffer->Rx_Data[4] & 0x1;
        }
        break;
        //通信类型24：电机主动报告帧数
        case (0x18):
        {
            RS05_Manage_Object->Target_Motor_CAN_ID = (CAN_Rx_Buffer->Header.Identifier & 0xFF00) >> 8;
            RS05_Manage_Object->Fault_Information = (CAN_Rx_Buffer->Header.Identifier & 0x3F0000) >> 16;
            RS05_Manage_Object->Gridlock_Overload_Fault = (CAN_Rx_Buffer->Header.Identifier & 0x100000) >> 20;
            RS05_Manage_Object->Magnetic_Coding_Fault = (CAN_Rx_Buffer->Header.Identifier & 0x80000) >> 19;
            RS05_Manage_Object->Overtemperature = (CAN_Rx_Buffer->Header.Identifier & 0x40000) >> 18;
            RS05_Manage_Object->Three_Phase_Overcurrent_Fault = (CAN_Rx_Buffer->Header.Identifier & 0x20000) >> 17;
            RS05_Manage_Object->Undervoltage_Fault = (CAN_Rx_Buffer->Header.Identifier & 0x10000) >> 16;
            RS05_Manage_Object->Mode_Status = (CAN_Rx_Buffer->Header.Identifier & 0xC00000) >> 22;

            //8字节数据包
            RS05_Manage_Object->Current_Angle = (CAN_Rx_Buffer->Rx_Data[0] << 8) | CAN_Rx_Buffer->Rx_Data[1];
            RS05_Manage_Object->Current_Omega = (CAN_Rx_Buffer->Rx_Data[2] << 8) | CAN_Rx_Buffer->Rx_Data[3];
            RS05_Manage_Object->Current_Torque = (CAN_Rx_Buffer->Rx_Data[4] << 8) | CAN_Rx_Buffer->Rx_Data[5];
            RS05_Manage_Object->Current_Temperature = (float)((int16_t)((CAN_Rx_Buffer->Rx_Data[6] << 8 ) |
                                                      CAN_Rx_Buffer->Rx_Data[7])) / 10.0f;
        }
        break;
        //通信类型26：版本号读取帧，通信类型2和通信类型26的反馈帧的29位标识符的bit28~24一样，而且通信类型26不常用
        //如果要使用通信类型26，记得注释通信类型2
        // case (0x2):
        // {
        //     RS05_Manage_Object->Target_Motor_CAN_ID = (CAN_Rx_Buffer->Header.Identifier & 0xFF00) >> 8;
        //     RS05_Manage_Object->Fault_Information = (CAN_Rx_Buffer->Header.Identifier & 0x3F0000) >> 16;
        //     RS05_Manage_Object->Gridlock_Overload_Fault = (CAN_Rx_Buffer->Header.Identifier & 0x100000) >> 20;
        //     RS05_Manage_Object->Magnetic_Coding_Fault = (CAN_Rx_Buffer->Header.Identifier & 0x80000) >> 19;
        //     RS05_Manage_Object->Overtemperature = (CAN_Rx_Buffer->Header.Identifier & 0x40000) >> 18;
        //     RS05_Manage_Object->Three_Phase_Overcurrent_Fault = (CAN_Rx_Buffer->Header.Identifier & 0x20000) >> 17;
        //     RS05_Manage_Object->Undervoltage_Fault = (CAN_Rx_Buffer->Header.Identifier & 0x10000) >> 16;
        //     RS05_Manage_Object->Mode_Status = (CAN_Rx_Buffer->Header.Identifier & 0xC00000) >> 22;
        //
        //     //8字节数据包，字节3~6为电机版本号，暂时不做处理
        // }
        // break;
    }

    //else if链在最坏情况下的执行效率是 O(N)，对于高频的CAN中断来说不够理想

}

// //控制模式———————————————————————————————————————————————————————————————————————————————————————————————————————————————
// //运控模式,上电之后的默认模式
// void Operation_Control_Mode(FDCAN_HandleTypeDef *hfdcan, float Target_Torque, float Target_Angle,
//                             float Target_Omega, float Send_Kp, float Send_Kd,
//                             RS05_Motor_Manage_Object* RS05_Manage_Object)
// {
//     //发送电机使能运行（通信类型 3）
//     uint32_t ID = Motor_Enable_Run_ID(RS05_Manage_Object);
//     CAN_Tx_Data_Motor_Enable_Run_Packet(RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送运控模式电机控制指令（通信类型 1）
//     uint16_t Torque = float_to_uint16 (Target_Torque, -5.5f, 5.5f, 16);
//     ID = Operation_Control_ID(Torque, RS05_Manage_Object);
//     CAN_Tx_Data_Operation_Control_Packet(Target_Angle, Target_Omega, Send_Kp, Send_Kd, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //参数依次为计算出的期望转矩，微分系数/阻尼，目标角速度，实际速度，比例系数，目标位置/角度，实际位置/角度，前馈转矩
//     //t_ref = Kd * (v_vset - v_actual) + Kp * (p_set - p_actual) + t_ff;电机内部闭环控制计算公式
// }
//
// //电流模式
// void Current_Mode(FDCAN_HandleTypeDef *hfdcan, float iq_ref, RS05_Motor_Manage_Object* RS05_Manage_Object)
// {
//     //发送单参数写入指令（通信类型 18）,将 runmode（运行模式）参数设置为 3
//     uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x7005, 3, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送电机使能运行帧（通信类型 3）
//     ID = Motor_Enable_Run_ID(RS05_Manage_Object);
//     CAN_Tx_Data_Motor_Enable_Run_Packet(RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //再次发送单参数写入指令（通信类型 18）,设置 iq_ref 参数为你想要设定的目标电流指令值
//     ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     Float_Uint_TypeDef Iq_ref = {.f = iq_ref};
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x7006, Iq_ref.u, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
// }
//
// //速度模式
// void Velocity_Mode(FDCAN_HandleTypeDef *hfdcan, float limit_cur, float acc_rad, float spd_ref,
//                    RS05_Motor_Manage_Object* RS05_Manage_Object)
// {
//     //发送电机模式参数写入指令（通信类型 18），将 runmode（运行模式）参数设置为 2
//     uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x7005, 2, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送电机使能运行帧（通信类型 3）
//     ID = Motor_Enable_Run_ID(RS05_Manage_Object);
//     CAN_Tx_Data_Motor_Enable_Run_Packet(RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送电机模式参数写入指令（通信类型 18），将 limit_cur（电流限制）参数设置为默认的最大电流指令16
//     ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     Float_Uint_TypeDef Limit_cur = {.f = limit_cur};
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x7018, Limit_cur.u, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送电机模式参数写入指令（通信类型 18），将 acc_rad（加速度）参数设置为默认的加速度指令20
//     ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     Float_Uint_TypeDef Acc_rad = {.f = acc_rad};
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x7022, Acc_rad.u, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送电机模式参数写入指令（通信类型 18），将 spd_ref（目标速度）参数设置
//     ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     Float_Uint_TypeDef Spd_ref = {.f = spd_ref};
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x700A, Spd_ref.u, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
// }
//
// //位置模式（CSP）
// void Location_Mode_CSP(FDCAN_HandleTypeDef *hfdcan, float limit_spd, float loc_ref,
//                        RS05_Motor_Manage_Object* RS05_Manage_Object)
// {
//     //发送电机模式参数写入指令（通信类型 18），将 runmode（运行模式）参数设置为 5
//     uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x7005, 5, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送电机使能运行帧（通信类型 3）
//     ID = Motor_Enable_Run_ID(RS05_Manage_Object);
//     CAN_Tx_Data_Motor_Enable_Run_Packet(RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送电机模式参数写入指令（通信类型 18），将 limit_spd（速度限制）参数设置为默认的最大速度指令
//     ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     Float_Uint_TypeDef Limit_spd = {.f = limit_spd};
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x7017, Limit_spd.u, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送电机模式参数写入指令（通信类型 18），将 loc_ref（目标位置）参数设置为默认的位置指令,手册没说
//     ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     Float_Uint_TypeDef Loc_ref_CSP = {.f = loc_ref};
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x7016, Loc_ref_CSP.u, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
// }
//
// //位置模式（PP）
// void Location_Mode_PP(FDCAN_HandleTypeDef *hfdcan, float vel_max, float acc_set, float loc_ref,
//                       RS05_Motor_Manage_Object* RS05_Manage_Object)
// {
//     //发送电机模式参数写入指令（通信类型 18），将 runmode（运行模式）参数设置为 1
//     uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x7005, 1, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送电机使能运行帧（通信类型 3）
//     ID = Motor_Enable_Run_ID(RS05_Manage_Object);
//     CAN_Tx_Data_Motor_Enable_Run_Packet(RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送电机模式参数写入指令（通信类型 18），将 vel_max 参数设置为默认的最大速度指令10
//     ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     Float_Uint_TypeDef Vel_max = {.f = vel_max};
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x7024, Vel_max.u, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送电机模式参数写入指令（通信类型 18），将 acc_set 参数设置为默认的加速度指令10
//     ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     Float_Uint_TypeDef Acc_set = {.f = acc_set};
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x7025, Acc_set.u, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送电机模式参数写入指令（通信类型 18），将 loc_ref 参数设置为默认的位置指令
//     ID = Single_Parameter_Write_ID(RS05_Manage_Object);
//     Float_Uint_TypeDef Loc_ref_PP = {.f = loc_ref};
//     CAN_Tx_Data_Single_Parameter_Write_Packet(0x7016, Loc_ref_PP.u, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
// }
//
// //停止驱动模式
// void  Stop_Running_Mode(FDCAN_HandleTypeDef *hfdcan, RS05_Motor_Manage_Object* RS05_Manage_Object)
// {
//     //发送电机停止帧（通信类型4）
//     uint32_t ID = Motor_Stop_Running_ID(RS05_Manage_Object);
//     CAN_Tx_Data_Motor_Stop_Running_Packet(0, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
// }

//发送RS05电机使能运行（通信类型 3）
void RS05_Motor_Enable(FDCAN_HandleTypeDef *hfdcan, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint32_t ID = Motor_Enable_Run_ID(RS05_Manage_Object);
    CAN_Tx_Data_Motor_Enable_Run_Packet(RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送运控模式电机控制指令（通信类型 1）
void Operation_Control_Mode(FDCAN_HandleTypeDef *hfdcan, float Target_Torque, float Target_Angle,
                            float Target_Omega, float Send_Kp, float Send_Kd,
                            RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint16_t Torque = float_to_uint16 (Target_Torque, -5.5f, 5.5f, 16);
    uint32_t ID = Operation_Control_ID(Torque, RS05_Manage_Object);
    CAN_Tx_Data_Operation_Control_Packet(Target_Angle, Target_Omega, Send_Kp, Send_Kd, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);

    //参数依次为计算出的期望转矩，微分系数/阻尼，目标角速度，实际速度，比例系数，目标位置/角度，实际位置/角度，前馈转矩
    //t_ref = Kd * (v_vset - v_actual) + Kp * (p_set - p_actual) + t_ff;电机内部闭环控制计算公式
}

//发送单参数写入指令（通信类型 18）,设置runmode（运行模式）参数;0: 运控模式;1: 位置模式（PP）;2: 速度模式;3: 电流模式;5:位置模式（CSP）
void Set_Mode(FDCAN_HandleTypeDef *hfdcan, uint8_t runmode, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
    CAN_Tx_Data_Single_Parameter_Write_Packet(0x7005, runmode, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送单参数写入指令（通信类型 18）,设置电流模式 Iq 指令
void Set_iq_ref(FDCAN_HandleTypeDef *hfdcan, float iq_ref, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
    Float_Uint_TypeDef Iq_ref = {.f = iq_ref};
    CAN_Tx_Data_Single_Parameter_Write_Packet(0x7006, Iq_ref.u, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送单参数写入指令（通信类型 18）,设置速度位置模式电流限制为默认的最大电流指令16
void Set_limit_cur(FDCAN_HandleTypeDef *hfdcan, float limit_cur, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
    Float_Uint_TypeDef Limit_cur = {.f = limit_cur};
    CAN_Tx_Data_Single_Parameter_Write_Packet(0x7018, Limit_cur.u, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送单参数写入指令（通信类型 18）,设置速度模式加速度acc_rad为默认的加速度指令20
void Set_acc_rad(FDCAN_HandleTypeDef *hfdcan, float acc_rad, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
    Float_Uint_TypeDef Acc_rad = {.f = acc_rad};
    CAN_Tx_Data_Single_Parameter_Write_Packet(0x7022, Acc_rad.u, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送单参数写入指令（通信类型 18）,设置转速模式转速指令
void Set_spd_ref(FDCAN_HandleTypeDef *hfdcan, float spd_ref, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
    Float_Uint_TypeDef Spd_ref = {.f = spd_ref};
    CAN_Tx_Data_Single_Parameter_Write_Packet(0x700A, Spd_ref.u, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送单参数写入指令（通信类型 18）,设置位置模式（CSP）速度限制
void Set_limit_spd(FDCAN_HandleTypeDef *hfdcan, float limit_spd, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
    Float_Uint_TypeDef Limit_spd = {.f = limit_spd};
    CAN_Tx_Data_Single_Parameter_Write_Packet(0x7017, Limit_spd.u, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送单参数写入指令（通信类型 18）,设置位置模式角度指令
void Set_loc_ref(FDCAN_HandleTypeDef *hfdcan, float loc_ref, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
    Float_Uint_TypeDef Loc_ref = {.f = loc_ref};
    CAN_Tx_Data_Single_Parameter_Write_Packet(0x7016, Loc_ref.u, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送单参数写入指令（通信类型 18）,设置位置模式（PP）速度为默认值10rad/s
void Set_vel_max(FDCAN_HandleTypeDef *hfdcan, float vel_max, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
    Float_Uint_TypeDef Vel_max = {.f = vel_max};
    CAN_Tx_Data_Single_Parameter_Write_Packet(0x7024, Vel_max.u, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送单参数写入指令（通信类型 18）,设置
void Set_acc_set(FDCAN_HandleTypeDef *hfdcan, float acc_set, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint32_t ID = Single_Parameter_Write_ID(RS05_Manage_Object);
    Float_Uint_TypeDef Acc_set = {.f = acc_set};
    CAN_Tx_Data_Single_Parameter_Write_Packet(0x7025, Acc_set.u, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}
//发送电机停止帧（通信类型4）
void RS05_Motor_Stop(FDCAN_HandleTypeDef *hfdcan, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint32_t ID = Motor_Stop_Running_ID(RS05_Manage_Object);
    CAN_Tx_Data_Motor_Stop_Running_Packet(0, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

/*---------------------------------RS05的MIT模式---------------------------------*/

//CAN发送缓冲区——————————————————————————————————————————————————————————————————————————————————————————————————————————
//命令1：使能电机操作的8位数据包打包
void MIT_CAN_Tx_Data_Enable_Motor_Operation_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[6] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0xFC;
}

//命令2：停止电机操作的8位数据包打包
void MIT_CAN_Tx_Data_Stop_Motor_Operation_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[6] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0xFD;
}

//命令3：MIT动态参数的8位数据包打包
void MIT_CAN_Tx_Data_MIT_Dynamic_Parameters_Packet(float Target_Angle, float Target_Omega,
                                               float Send_Kp, float Send_Kd, float Target_Torque,
                                               RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    uint16_t angle_uint  = float_to_uint16 (Target_Angle, -4 * PI, 4 * PI, 16);
    uint16_t omega_uint  = float_to_uint16 (Target_Omega, -50.0f, 50.0f, 12);
    uint16_t kp_uint     = float_to_uint16 (Send_Kp, 0.0f, 500.0f, 12);
    uint16_t kd_uint     = float_to_uint16 (Send_Kd, 0.0f, 5.0f, 12);
    uint16_t torque_uint = float_to_uint16 (Target_Torque, -5.5f, 5.5f, 12);

    //大端模式
    RS05_Manage_Object->CAN_Tx_Data[0] = (angle_uint & 0xFF00) >> 8;
    RS05_Manage_Object->CAN_Tx_Data[1] = angle_uint & 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[2] = (omega_uint & 0xFF0) >> 4;
    RS05_Manage_Object->CAN_Tx_Data[3] = ((omega_uint & 0xF) << 4) | ((kp_uint & 0xF00) >> 8);
    RS05_Manage_Object->CAN_Tx_Data[4] = kp_uint & 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = (kd_uint & 0xFF0) >> 4;
    RS05_Manage_Object->CAN_Tx_Data[6] = ((kd_uint & 0xF) << 4) | ((torque_uint & 0xF00) >> 8);
    RS05_Manage_Object->CAN_Tx_Data[7] = torque_uint & 0xFF;
}

//命令4：设置零点（非位置模式）的8位数据包打包
void MIT_CAN_Tx_Data_Set_Zero_Position_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[6] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0xFE;
}

//命令5：清处错误并读取故障状态的8位数据包打包,清除电机报错时，F_CMD置0xFF；查询电机当前的故障代码时，F_CMD置0x00
void MIT_CAN_Tx_Data_Clear_Errors_And_Read_Fault_Status_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[6] = F_CMD;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0xFB;
}

//命令6：设定操作模式的8位数据包打包，F_CMD为操作模式，0为运动控制模式（默认模式），1为位置模式，2为速度模式
void MIT_CAN_Tx_Data_Set_Operation_Mode_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[6] = F_CMD;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0xFC;
}

//命令7：修改电机CANID的8位数据包打包，F_CMD为电机预设ID
void MIT_CAN_Tx_Data_Modify_Motor_CAN_ID_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[6] = F_CMD;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0xFA;
}

//命令8：更改通信协议（重新上电生效）的8位数据包打包，F_CMD为电机协议类型，0为私有协议（默认），1为CANopen协议，2为MIT协议
void MIT_CAN_Tx_Data_Change_Communication_Protocol_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[6] = F_CMD;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0xFD;
}

//命令9：修改主机CANID的8位数据包打包，F_CMD为主机预设ID
void MIT_CAN_Tx_Data_Modify_Host_CAN_ID_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[6] = F_CMD;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0x01;
}

//命令10：位置模式控制命令的8位数据包打包,参数为目标位置（rad），目标速度（rad/s）
void MIT_CAN_Tx_Data_Position_Mode_Control_Packet(float Target_Position, float Target_Speed,
                                                  RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    Float_Uint_TypeDef Position = {.f = Target_Position};
    Float_Uint_TypeDef Speed = {.f = Target_Speed};

    RS05_Manage_Object->CAN_Tx_Data[0] = Position.b[0];
    RS05_Manage_Object->CAN_Tx_Data[1] = Position.b[1];
    RS05_Manage_Object->CAN_Tx_Data[2] = Position.b[2];
    RS05_Manage_Object->CAN_Tx_Data[3] = Position.b[3];
    RS05_Manage_Object->CAN_Tx_Data[4] = Speed.b[0];
    RS05_Manage_Object->CAN_Tx_Data[5] = Speed.b[1];
    RS05_Manage_Object->CAN_Tx_Data[6] = Speed.b[2];
    RS05_Manage_Object->CAN_Tx_Data[7] = Speed.b[3];
}

//命令11：速度模式控制命令的8位数据包打包参数为目标速度（rad/s），电流限制（A）
void MIT_CAN_Tx_Data_Velocity_Mode_Control_Packet(float Target_Speed, float Current_Limit,
                                                  RS05_Motor_Manage_Object *RS05_Manage_Object )
{
    Float_Uint_TypeDef Speed = {.f = Target_Speed};
    Float_Uint_TypeDef Limit = {.f = Current_Limit};

    RS05_Manage_Object->CAN_Tx_Data[0] = Speed.b[0];
    RS05_Manage_Object->CAN_Tx_Data[1] = Speed.b[1];
    RS05_Manage_Object->CAN_Tx_Data[2] = Speed.b[2];
    RS05_Manage_Object->CAN_Tx_Data[3] = Speed.b[3];
    RS05_Manage_Object->CAN_Tx_Data[4] = Limit.b[0];
    RS05_Manage_Object->CAN_Tx_Data[5] = Limit.b[1];
    RS05_Manage_Object->CAN_Tx_Data[6] = Limit.b[2];
    RS05_Manage_Object->CAN_Tx_Data[7] = Limit.b[3];
}

//命令12：电机数据保存
void MIT_CAN_Tx_Data_Motor_Data_Save_Packet(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[6] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0xF8;
}

//命令13：电机主动上报,其中 F_CMD 字节为电机协议类型,其中 0 为不上报（默认）,1为上报
void MIT_CAN_Tx_Data_Motor_Active_Report_Packet(uint8_t F_CMD, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[6] = F_CMD;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0xF9;
}

//指令 14：电机读参数的8位数据包打包，参数为要读取的参数索引
void MIT_CAN_Tx_Data_Motor_Parameter_Read_Packet(uint16_t index, RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = index & 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = (index & 0xFF00) >> 8;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[4] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[5] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[6] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[7] = 0x0;
}

//指令 15：电机写参数的8位数据包打包，参数为要读取的参数索引
void MIT_CAN_Tx_Data_Motor_Parameter_Write_Packet(uint16_t index, uint32_t parameter_data,
                                                  RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    RS05_Manage_Object->CAN_Tx_Data[0] = index & 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[1] = (index & 0xFF00) >> 8;
    RS05_Manage_Object->CAN_Tx_Data[2] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[3] = 0x0;
    RS05_Manage_Object->CAN_Tx_Data[4] = parameter_data & 0xFF;
    RS05_Manage_Object->CAN_Tx_Data[5] = (parameter_data & 0xFF00) >> 8;
    RS05_Manage_Object->CAN_Tx_Data[6] = (parameter_data & 0xFF0000) >> 16;
    RS05_Manage_Object->CAN_Tx_Data[7] = (parameter_data & 0xFF000000) >> 24;
}

//发送数据帧11位标识符计算—————————————————————————————————————————————————————————————————————————————————————————————————
//命令10：位置模式控制
uint16_t MIT_Position_Mode_Calculate_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return (0x1 << 8) | RS05_Manage_Object->MOTOR_CAN_ID;
}

//命令11：速度模式控制
uint16_t MIT_Velocity_Mode_Calculate_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return (0x2 << 8) | RS05_Manage_Object->MOTOR_CAN_ID;
}

//指令14：电机读参数
uint16_t MIT_Motor_Parameter_Read_Calculate_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return (0x3 << 8) | RS05_Manage_Object->MOTOR_CAN_ID;
}

//指令 15：电机写参数
uint16_t MIT_Motor_Parameter_Write_Calculate_ID(RS05_Motor_Manage_Object *RS05_Manage_Object)
{
    return (0x4 << 8) | RS05_Manage_Object->MOTOR_CAN_ID;
}

//RS05电机MIT模式下的反馈帧解析————————————————————————————————————————————————————————————————————————————————————————————
void MIT_CAN_RS05_Call_Back(Struct_FDCAN_Rx_Buffer* CAN_Rx_Buffer, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    //switch不支持任何形式的变量运算或指针寻址,switch-case语句的case标签必须是在编译时就能确定的整型常量
    //MIT模式的反馈帧类型只有两种，所以可以用else if链
    uint16_t ID = CAN_Rx_Buffer->Header.Identifier;
    //响应命令1：数据反馈电机状态
    if (ID == RS05_Manage_Object->HOST_CAN_ID)
    {
        if (CAN_Rx_Buffer->Rx_Data[0] != RS05_Manage_Object->MOTOR_CAN_ID)
        {
            //如果反馈帧的电机ID与当前管理对象的电机ID不匹配，说明这条反馈帧不是针对当前管理对象的，直接丢弃
            return;
        }

        RS05_Manage_Object->Motor_CAN_ID = CAN_Rx_Buffer->Rx_Data[0];
        RS05_Manage_Object->Current_Angle = (CAN_Rx_Buffer->Rx_Data[1] << 8) | CAN_Rx_Buffer->Rx_Data[2];
        RS05_Manage_Object->Current_Omega = (CAN_Rx_Buffer->Rx_Data[3] << 4) |
                                            ((CAN_Rx_Buffer->Rx_Data[4] & 0xF0) >> 4);
        RS05_Manage_Object->Current_Torque = ((CAN_Rx_Buffer->Rx_Data[4] & 0x0F) << 8) |
                                             CAN_Rx_Buffer->Rx_Data[5];
        RS05_Manage_Object->Current_Temperature = (float)((int16_t)((CAN_Rx_Buffer->Rx_Data[6] << 8) |
                                                  CAN_Rx_Buffer->Rx_Data[7])) / 10.0f;
    }
    //响应命令2:MCU识别
    // else if (ID == RS05_Manage_Object->MOTOR_CAN_ID)
    // {
    //     //8字节数据包都为64位MCU唯一标识符，暂不处理
    // }
    //电机读参数的应答帧
    else if (ID == ((0x3 << 8) | RS05_Manage_Object->MOTOR_CAN_ID))
    {
        RS05_Manage_Object->Index = CAN_Rx_Buffer->Rx_Data[0] | (CAN_Rx_Buffer->Rx_Data[1] << 8);
        RS05_Manage_Object->Parameter = CAN_Rx_Buffer->Rx_Data[4] | (CAN_Rx_Buffer->Rx_Data[5] << 8) |
                                             (CAN_Rx_Buffer->Rx_Data[6] << 16) | (CAN_Rx_Buffer->Rx_Data[7] << 24);
    }
    //电机写参数的应答帧
    else if (ID == ((0x4 << 8) | RS05_Manage_Object->MOTOR_CAN_ID))
    {
        RS05_Manage_Object->Index = CAN_Rx_Buffer->Rx_Data[0] | (CAN_Rx_Buffer->Rx_Data[1] << 8);
        RS05_Manage_Object->Parameter = CAN_Rx_Buffer->Rx_Data[4] | (CAN_Rx_Buffer->Rx_Data[5] << 8) |
                                             (CAN_Rx_Buffer->Rx_Data[6] << 16) | (CAN_Rx_Buffer->Rx_Data[7] << 24);
    }
}


// //MIT控制模式———————————————————————————————————————————————————————————————————————————————————————————————————————————
// //运控模式
// void MIT_Motion_Control_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Angle, float Target_Omega,
//                              float Send_Kp, float Send_Kd, float Target_Torque,
//                              RS05_Motor_Manage_Object* RS05_Manage_Object)
// {
//     //发送电机使能指令（指令 1）
//     uint16_t ID = RS05_Manage_Object->MOTOR_CAN_ID;
//     MIT_CAN_Tx_Data_Enable_Motor_Operation_Packet(RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送运控指令（指令 3）以激活动态参数控制
//
//     MIT_CAN_Tx_Data_MIT_Dynamic_Parameters_Packet(Target_Angle, Target_Omega, Send_Kp, Send_Kd, Target_Torque,
//                                                   RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //在需要时，发送电机停止指令（指令 2）以停止运行
//     //MIT_CAN_Tx_Data_Stop_Motor_Operation_Packet(RS05_Manage_Object);
//     //FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
// }
//
// //速度模式
// void MIT_Velocity_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Speed, float Current_Limit,
//                        RS05_Motor_Manage_Object* RS05_Manage_Object)
// {
//     //发送“设置运行模式指令”（指令 6）并设定模式 = 2（速度模式），来配置电机的运行模式
//     uint16_t ID = RS05_Manage_Object->MOTOR_CAN_ID;
//     MIT_CAN_Tx_Data_Set_Operation_Mode_Packet(0x02, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送“电机使能指令”（指令 1）来激活电机
//     MIT_CAN_Tx_Data_Enable_Motor_Operation_Packet(RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送“速度模式控制指令”（指令 11）来设置最大电流（绝对值）和目标速度
//     ID = MIT_Velocity_Mode_Calculate_ID(RS05_Manage_Object);
//     MIT_CAN_Tx_Data_Velocity_Mode_Control_Packet(Target_Speed, Current_Limit, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //如需停止，发送“电机停止指令”（指令 2）
//     //MIT_CAN_Tx_Data_Stop_Motor_Operation_Packet(RS05_Manage_Object);
//     //FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
// }
//
// //位置模式（CSP-循环同步位置）
// void MIT_Position_Mode_CSP(FDCAN_HandleTypeDef* hfdcan, float Target_Position, float Target_Speed,
//                            RS05_Motor_Manage_Object* RS05_Manage_Object)
// {
//     //发送“设置运行模式指令”（指令 6）并设定模式 = 1（位置模式），来配置电机的运行模式
//     uint16_t ID = RS05_Manage_Object->MOTOR_CAN_ID;
//     MIT_CAN_Tx_Data_Set_Operation_Mode_Packet(0x01, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送“电机使能指令”（指令 1）来激活电机
//     MIT_CAN_Tx_Data_Enable_Motor_Operation_Packet(RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //发送“位置模式控制指令”（指令 10）来设置最大速度（绝对值）和目标位置
//     ID = MIT_Position_Mode_Calculate_ID(RS05_Manage_Object);
//     MIT_CAN_Tx_Data_Position_Mode_Control_Packet(Target_Position, Target_Speed, RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
//
//     //如需停止，发送“电机停止指令”（指令 2）
//     //MIT_CAN_Tx_Data_Stop_Motor_Operation_Packet(RS05_Manage_Object);
//     //FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
// }
//
// //停止运行模式
// void MIT_Stop_Mode(FDCAN_HandleTypeDef* hfdcan, RS05_Motor_Manage_Object* RS05_Manage_Object)
// {
//     //发送电机停止指令（指令 2）以停止运行
//     uint16_t ID = RS05_Manage_Object->MOTOR_CAN_ID;
//     MIT_CAN_Tx_Data_Stop_Motor_Operation_Packet(RS05_Manage_Object);
//     FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
// }

//MIT模式电机使能,发送“电机使能指令”（指令 1）来激活电机
void MIT_RS05_Enable(FDCAN_HandleTypeDef* hfdcan, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint16_t ID = RS05_Manage_Object->MOTOR_CAN_ID;
    MIT_CAN_Tx_Data_Enable_Motor_Operation_Packet(RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送运控指令（指令 3）以激活动态参数控制
void MIT_Motion_Control_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Angle, float Target_Omega,
                             float Send_Kp, float Send_Kd, float Target_Torque,
                             RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint16_t ID = RS05_Manage_Object->MOTOR_CAN_ID;
    MIT_CAN_Tx_Data_MIT_Dynamic_Parameters_Packet(Target_Angle, Target_Omega, Send_Kp, Send_Kd, Target_Torque,
                                                  RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送“电机停止指令”（指令 2）以停止运行
void MIT_Stop(FDCAN_HandleTypeDef* hfdcan, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint16_t ID = RS05_Manage_Object->MOTOR_CAN_ID;
    MIT_CAN_Tx_Data_Stop_Motor_Operation_Packet(RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送“设置运行模式指令”（指令 6）并设定模式，来配置电机的运行模式
void MIT_Set_Mode(FDCAN_HandleTypeDef* hfdcan, uint8_t mode, RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint16_t ID = RS05_Manage_Object->MOTOR_CAN_ID;
    MIT_CAN_Tx_Data_Set_Operation_Mode_Packet(mode, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送“速度模式控制指令”（指令 11）来设置最大电流（绝对值）和目标速度
void MIT_Speed_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Speed, float Current_Limit,
                    RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint16_t ID = MIT_Velocity_Mode_Calculate_ID(RS05_Manage_Object);
    MIT_CAN_Tx_Data_Velocity_Mode_Control_Packet(Target_Speed, Current_Limit, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

//发送“位置模式控制指令”（指令 10）来设置最大速度（绝对值）和目标位置
void MIT_Position_Mode(FDCAN_HandleTypeDef* hfdcan, float Target_Position, float Target_Speed,
                       RS05_Motor_Manage_Object* RS05_Manage_Object)
{
    uint16_t ID = MIT_Position_Mode_Calculate_ID(RS05_Manage_Object);
    MIT_CAN_Tx_Data_Position_Mode_Control_Packet(Target_Position, Target_Speed, RS05_Manage_Object);
    FDCAN_Send_Data(hfdcan, ID, FDCAN_EXTENDED_ID, RS05_Manage_Object->CAN_Tx_Data);
}

/*=================================================读取电机反馈值=================================================*/
float RS05_Get_Now_Angle(RS05_Motor_Manage_Object *motor)
{
    return motor->Current_Angle * (25.14f / 65535.0f) - 12.57f;
}

float RS05_Get_Now_Omega(RS05_Motor_Manage_Object *motor)
{
    return motor->Current_Omega * (100.0f / 65535.0f) - 50.0f;
}

float RS05_Get_Now_Torque(RS05_Motor_Manage_Object *motor)
{
    return motor->Current_Torque * (11.0f / 65535.0f) - 5.5f;
}

float RS05_Get_Now_Temperature(RS05_Motor_Manage_Object *motor)
{
    return motor->Current_Temperature;
}

float MIT_RS05_Get_Now_Omega(RS05_Motor_Manage_Object *motor)
{
    return motor->Current_Omega * (100.0f / 4095.0f) - 50.0f;
}

float MIT_RS05_Get_Now_Torque(RS05_Motor_Manage_Object *motor)
{
    return motor->Current_Torque * (11.0f / 4095.0f) - 5.5f;
}

void RS05_Set_Target_Angle(RS05_Motor_Manage_Object *motor, float target_angle)
{
    motor->Target_Angle = target_angle;
}

void RS05_Set_Target_Omega(RS05_Motor_Manage_Object *motor, float target_omega)
{
    motor->Target_Omega = target_omega;
}

void RS05_Set_Target_Torque(RS05_Motor_Manage_Object *motor, float target_torque)
{
    motor->Target_Torque = target_torque;
}
