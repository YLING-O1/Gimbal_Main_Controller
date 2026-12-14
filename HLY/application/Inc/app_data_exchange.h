/**
 * @file app_data_exchange.h
 * @brief 云台与底盘通过 FDCAN3 交换遥控通道、IMU 数据和运行状态的帧定义与接口。
 * @author YLING
 * @date 2026/12/14
 *
 * 云台通过 0x302 和 0x303 发送 CH1~CH8 的脉宽，单位为微秒。
 * 底盘通过 0x101~0x105 回传 IMU 数据，通过 0x106 回传运行状态。
 */

#ifndef GIMBAL_MAIN_CONTROLLER_APP_DATA_EXCHANGE_H
#define GIMBAL_MAIN_CONTROLLER_APP_DATA_EXCHANGE_H

#include <stdbool.h>
#include "alg_rotation_matrix.h"
#include "drv_can.h"
#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GIMBAL_TO_CHASSIS_STATUS_ID       0x301U
#define GIMBAL_TO_CHASSIS_RC_CH1_4_ID     0x302U
#define GIMBAL_TO_CHASSIS_RC_CH5_8_ID     0x303U
#define GIMBAL_TO_CHASSIS_FRAME_SIZE      8U
#define GIMBAL_TO_CHASSIS_VERSION         1U

/** @brief 在 MX_FDCAN3_Init() 后调用以启动板间总线，已启动时返回 HAL_OK。 */
HAL_StatusTypeDef App_Data_Exchange_Init(void);

/* ------------------------------- 云台 → 底盘 ------------------------------- */
/**
 * @brief 将 CRSF 的 CH1~CH8 依次加入 FDCAN3 发送队列。
 * @details 在 FDCAN3 启动后，由主循环在 CRSF_Process() 解析到新通道数据时调用。
 *          每帧为 8 字节经典 CAN 标准帧，每路为大端 uint16_t 脉宽（1000~2000 µs）。
 *          0x302 的 D0~D1、D2~D3、D4~D5、D6~D7 依次为 CH1、CH2、CH3、CH4。
 *          0x303 的相同位置依次为 CH5、CH6、CH7、CH8。
 * @retval HAL_OK 两帧均已入队。
 * @retval HAL_BUSY 发送队列不足两个空位，本次未入队。
 * @retval HAL_ERROR 遥控数据无效、FDCAN3 未启动或发送失败。
 * @note 两帧独立入队，第二帧失败时第一帧可能已发出。
 */
HAL_StatusTypeDef App_Data_Exchange_Send_Remote(void);

/* ------------------------------- 底盘 → 云台 ------------------------------- */
/**
 * @brief 底盘回传给云台的帧布局约定（全部为 8 字节经典 CAN 标准帧）。
 * @details 底盘每个发送周期按 0x101 → 0x102 → 0x103 → 0x104 → 0x105 → 0x106 的顺序
 *          依次发送，状态帧的序号每个周期自增，到 255 回绕到 0，用于检测帧丢失与数据新鲜度。
 *   - 0x101：D0~D3 为 Accel_X，D4~D7 为 Accel_Y；
 *   - 0x102：D0~D3 为 Accel_Z，D4~D7 为 Gyro_X；
 *   - 0x103：D0~D3 为 Gyro_Y，D4~D7 为 Gyro_Z；
 *   - 0x104：D0~D3 为 Roll，D4~D7 为 Pitch；
 *   - 0x105：D0~D3 为 Yaw，D4~D7 为温度；
 *   - 0x106：D0 为协议版本（当前 1）；D1 为发送序号（0~255 回绕）；
 *            D2 的 bit0 为原始 IMU 有效，bit1 为结算数据有效，bit2~7 填 0；
 *            D3~D6 为底盘运行时间（uint32_t，ms，大端）；D7 保留填 0。
 *   数据帧中的 float 为 IEEE-754 单精度、小端字节序（与 STM32G4 内存序一致）。
 *   单位约定：加速度计 m/s²，陀螺仪 rad/s，欧拉角 rad，温度 ℃。
 */

/** 底盘 IMU 与结算数据的共享结构体，由接收回调写入，算法侧经指针使用。 */
extern Struct_IMU_Data chassis_imu;

/** 状态帧 0x106 解码后的共享状态。 */
typedef struct
{
    uint32_t uptime_ms;      /**< 状态帧携带的底盘 HAL 时钟读数，单位 ms。 */
    uint8_t version;         /**< 底盘侧协议版本，当前应为 1。 */
    uint8_t sequence;        /**< 状态帧发送序号，每周期自增，0~255 回绕。 */
    bool imu_valid;          /**< 底盘原始 IMU（加速度计/陀螺仪）数据有效。 */
    bool solved_valid;       /**< 底盘结算数据（欧拉角/温度）有效。 */
} Struct_Chassis_To_Gimbal_Status;

/** 状态帧 0x106 的共享状态，由接收回调写入。 */
extern Struct_Chassis_To_Gimbal_Status chassis_status;

/**
 * @brief FDCAN3 接收回调：解析底盘回传的 IMU 与结算数据。
 * @param Rx_Buffer drv_can 收到的帧头和 8 字节数据区。
 * @details 经 CAN_Init(&hfdcan3, App_Data_Exchange_Chassis_Callback) 注册后，
 *          由 drv_can 在 FDCAN3 接收中断中调用；数据帧解码结果写入 chassis_imu，
 *          状态帧 0x106 的解码结果写入 chassis_status。
 *          使用前需保证 FDCAN3 的接收滤波器放行 0x101~0x10F（例如 ID 0x100、掩码 0x7F0）。
 */
void App_Data_Exchange_Chassis_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer);

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_MAIN_CONTROLLER_APP_DATA_EXCHANGE_H */
