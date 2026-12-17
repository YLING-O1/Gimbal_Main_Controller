/**
 * @file app_data_exchange.c
 * @brief 通过 FDCAN3 向底盘发送遥控通道数据并解析底盘回传的 IMU 和状态帧。
 * @author YLING
 * @date 2026/12/14
 *
 * 在主循环中读取 CRSF 的 CH1~CH8 脉宽，以大端字节序组装两帧经典 CAN 数据。
 * 接收中断回调解析 0x101~0x106 帧，更新 chassis_imu 和 chassis_status。
 */

#include "app_data_exchange.h"
#include "app_IMU.h"
#include "drv_can.h"
#include "dvc_CRSF.h"
#include <string.h>

Struct_IMU_Data chassis_imu = {0};
Struct_Chassis_To_Gimbal_Status chassis_status = {0};

HAL_StatusTypeDef App_Data_Exchange_Init(void)
{
    if (HAL_FDCAN_GetState(&hfdcan3) == HAL_FDCAN_STATE_BUSY)
    {
        return HAL_OK;
    }
    return HAL_FDCAN_Start(&hfdcan3);
}

HAL_StatusTypeDef App_Data_Exchange_Send_Remote(void)
{
    if (CRSF_IsFailsafe() || HAL_FDCAN_GetState(&hfdcan3) != HAL_FDCAN_STATE_BUSY)
    {
        return HAL_ERROR;
    }

    /* 发送前确认队列至少能容纳两帧，避免只排入前四个通道。 */
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan3) < 2U)
    {
        return HAL_BUSY;
    }

    /* 先组好两帧，每路占两个字节，高字节在前。 */
    uint8_t tx_data[2U * GIMBAL_TO_CHASSIS_FRAME_SIZE];
    for (uint8_t i = 0U; i < 8U; ++i)
    {
        uint16_t channel_us = CRSF_GetUs(i);
        Math_Endian_Reverse_16_Copy(&channel_us, &tx_data[i * sizeof(channel_us)]);
    }

    HAL_StatusTypeDef status = FDCAN_Send_Data(&hfdcan3, GIMBAL_TO_CHASSIS_RC_CH1_4_ID,
                                              FDCAN_STANDARD_ID, tx_data);
    if (status != HAL_OK)
    {
        return status;
    }

    return FDCAN_Send_Data(&hfdcan3, GIMBAL_TO_CHASSIS_RC_CH5_8_ID,
                           FDCAN_STANDARD_ID, &tx_data[GIMBAL_TO_CHASSIS_FRAME_SIZE]);
}

void App_Data_Exchange_Chassis_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer)
{
    if (Rx_Buffer == NULL || Rx_Buffer->Header.IdType != FDCAN_STANDARD_ID ||
        Rx_Buffer->Header.RxFrameType != FDCAN_DATA_FRAME ||
        Rx_Buffer->Header.FDFormat != FDCAN_CLASSIC_CAN ||
        Rx_Buffer->Header.DataLength != FDCAN_DLC_BYTES_8)
    {
        return;
    }

    if (Rx_Buffer->Header.Identifier < 0x101U || Rx_Buffer->Header.Identifier > 0x110U)
    {
        return;
    }

    /* 数据帧每帧携带两个 IEEE-754 单精度小端 float，与 STM32G4 内存序一致。 */
    Float_Uint_TypeDef value_0 = {0};
    Float_Uint_TypeDef value_1 = {0};

    switch (Rx_Buffer->Header.Identifier)
    {
        case 0x101U:
            memcpy(value_0.b, &Rx_Buffer->Rx_Data[0], sizeof(value_0.b));
            memcpy(value_1.b, &Rx_Buffer->Rx_Data[4], sizeof(value_1.b));
            chassis_imu.Accel_X = value_0.f;
            chassis_imu.Accel_Y = value_1.f;
            break;
        case 0x102U:
            memcpy(value_0.b, &Rx_Buffer->Rx_Data[0], sizeof(value_0.b));
            memcpy(value_1.b, &Rx_Buffer->Rx_Data[4], sizeof(value_1.b));
            chassis_imu.Accel_Z = value_0.f;
            chassis_imu.Gyro_X = value_1.f;
            break;
        case 0x103U:
            memcpy(value_0.b, &Rx_Buffer->Rx_Data[0], sizeof(value_0.b));
            memcpy(value_1.b, &Rx_Buffer->Rx_Data[4], sizeof(value_1.b));
            chassis_imu.Gyro_Y = value_0.f;
            chassis_imu.Gyro_Z = value_1.f;
            break;
        case 0x104U:
            memcpy(value_0.b, &Rx_Buffer->Rx_Data[0], sizeof(value_0.b));
            memcpy(value_1.b, &Rx_Buffer->Rx_Data[4], sizeof(value_1.b));
            chassis_imu.Roll = value_0.f;
            chassis_imu.Pitch = value_1.f;
            break;
        case 0x105U:
            memcpy(value_0.b, &Rx_Buffer->Rx_Data[0], sizeof(value_0.b));
            memcpy(value_1.b, &Rx_Buffer->Rx_Data[4], sizeof(value_1.b));
            chassis_imu.Yaw = value_0.f;
            chassis_imu.temperature = value_1.f;
            break;
        case 0x106U:
        {
            const uint8_t flags = Rx_Buffer->Rx_Data[2];
            chassis_status.version      = Rx_Buffer->Rx_Data[0];
            chassis_status.sequence     = Rx_Buffer->Rx_Data[1];
            chassis_status.imu_valid    = (flags & (1U << 0)) != 0U;   /* bit0 原始 IMU 有效 */
            chassis_status.solved_valid = (flags & (1U << 1)) != 0U;   /* bit1 结算数据有效 */
            /* D3~D6 为底盘运行时间，大端；G4 按小端存储，用驱动层拷贝转换还原。 */
            Math_Endian_Reverse_32_Copy(&Rx_Buffer->Rx_Data[3], &chassis_status.uptime_ms);
        }
            break;
        default:
            /* 0x107~0x110 保留帧暂不处理。 */
            break;
    }
}
