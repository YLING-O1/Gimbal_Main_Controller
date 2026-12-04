/**
 * @file app_data_exchange.c
 * @brief 云台板间状态采集、经典 CAN 标准帧组包与 FDCAN3 收发实现。
 * @author YLING
 * @date 2026/12/03
 *
 * 发送侧从应用状态和 FDCAN3 采集快照，按固定字节位置编码到本次发送的缓冲区，
 * 复用 drv_can 的 FDCAN_Send_Data，由调用方决定发送周期并检查入队结果。
 *
 * 接收侧在 FDCAN3 中断回调中解析底盘按约定顺序回传的 0x101~0x105 数据帧与
 * 0x106 状态帧，数据帧解码结果写入 chassis_imu，状态帧解码结果写入 chassis_status。
 */

#include "app_data_exchange.h"
#include "drv_can.h"
#include <string.h>

HAL_StatusTypeDef App_Data_Exchange_Init(void)
{
    if (HAL_FDCAN_GetState(&hfdcan3) == HAL_FDCAN_STATE_BUSY)
    {
        return HAL_OK;
    }
    return HAL_FDCAN_Start(&hfdcan3);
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
