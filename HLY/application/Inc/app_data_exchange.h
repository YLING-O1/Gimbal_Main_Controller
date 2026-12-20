/**
 * @file app_data_exchange.h
 * @brief 云台与底盘通过 FDCAN3 交换遥控通道、IMU 数据和运行状态的帧定义与接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 云台通过 0x302 和 0x303 发送 CH1 至 CH8 的脉宽（µs），通过 0x301 及 0x304 至 0x309 发送状态和反馈。
 * 底盘通过 0x101 至 0x105 回传 IMU 数据，通过 0x106 回传运行状态。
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

#define GIMBAL_TO_CHASSIS_STATUS_ID          0x301U
#define GIMBAL_TO_CHASSIS_RC_CH1_4_ID        0x302U
#define GIMBAL_TO_CHASSIS_RC_CH5_8_ID        0x303U
#define GIMBAL_TO_CHASSIS_YAW_MOTOR_ID       0x304U
#define GIMBAL_TO_CHASSIS_IMU_ACC_XY_ID      0x305U
#define GIMBAL_TO_CHASSIS_IMU_ACCZ_GX_ID     0x306U
#define GIMBAL_TO_CHASSIS_IMU_GYRO_YZ_ID     0x307U
#define GIMBAL_TO_CHASSIS_IMU_RP_ID          0x308U
#define GIMBAL_TO_CHASSIS_IMU_YAW_T_ID       0x309U
#define GIMBAL_TO_CHASSIS_FEEDBACK_PERIOD_MS 5U   /* 200 Hz，可调为 2 */
#define GIMBAL_TO_CHASSIS_FRAME_SIZE         8U
#define GIMBAL_TO_CHASSIS_VERSION            1U
#define CHASSIS_TO_GIMBAL_VERSION            1U
#define CHASSIS_TO_GIMBAL_TIMEOUT_MS         100U

extern volatile uint32_t last_chassis_rx_ms;
extern volatile bool chassis_rx_valid;

/**
 * @brief 底盘状态帧 0x106 解码结果。
 *
 * 由 FDCAN3 接收回调更新，原始惯性数据与姿态解算结果分别使用独立的有效标志。
 */
typedef struct
{
    uint32_t uptime_ms;      /**< 底盘发送状态帧时的 HAL 系统时钟读数（ms）。 */
    uint8_t version;         /**< 底盘侧协议版本，当前约定为 1。 */
    uint8_t sequence;        /**< 状态帧序号，按 8 位无符号数从 255 回绕到 0。 */
    bool imu_valid;          /**< 标志字节位 0，表示加速度计和陀螺仪原始数据有效。 */
    bool solved_valid;       /**< 标志字节位 1，表示底盘姿态与温度数据有效。 */
} Struct_Chassis_To_Gimbal_Status;

/** 底盘 IMU 与结算数据的共享结构体，由接收回调写入，算法侧经指针使用。 */
extern Struct_IMU_Data chassis_imu;

/** 状态帧 0x106 的共享状态，由接收回调写入。 */
extern Struct_Chassis_To_Gimbal_Status chassis_status;

/**
 * @brief 短临界区内原子读取底盘 IMU 与状态快照，并自动检查超时。
 * @param imu_out    输出底盘 IMU 快照，可传 NULL。
 * @param status_out 输出底盘状态快照，可传 NULL。
 * @retval true  CAN 链路正常，已收到完整帧且未超时（传感器是否可用仍须检查 status_out->imu_valid / solved_valid）。
 * @retval false 未收到完整帧或已超过 CHASSIS_TO_GIMBAL_TIMEOUT_MS（输出已清零）。
 */
bool App_Data_Exchange_Get_Chassis_Snapshot(Struct_IMU_Data *imu_out,
                                            Struct_Chassis_To_Gimbal_Status *status_out);

/** @brief 底盘回传是否失联/超时。 */
bool App_Data_Exchange_Is_Chassis_Timeout(void);

/**
 * @brief 在 MX_FDCAN3_Init() 之后调用一次，内部通过 CAN_Init 注册接收回调并启动总线。
 */
HAL_StatusTypeDef App_Data_Exchange_Init(void);

/* ------------------------------- 云台 → 底盘 ------------------------------- */
/**
 * @brief 将 CH1 至 CH8 的遥控脉宽分两帧发送给底盘。
 *
 * 在 FDCAN3 启动后，由主循环在 CRSF_Process() 解析到新通道数据时调用。
 * 每路脉宽按大端 uint16_t 编码（1000 至 2000 µs）。0x302 的 D0 至 D7 每两个字节依次表示 CH1 至 CH4。
 * 0x303 的相同位置依次表示 CH5 至 CH8。
 *
 * @retval HAL_OK 两帧均已入队。
 * @retval HAL_BUSY 发送队列不足两个空位，本次未入队。
 * @retval HAL_ERROR 遥控数据无效、FDCAN3 未启动或发送失败。
 * @note 两帧独立入队，第二帧失败时第一帧可能已发出。
 */
HAL_StatusTypeDef App_Data_Exchange_Send_Remote(void);

/**
 * @brief 分帧发送 Yaw 电机、云台 IMU 和运行状态（全部为 8 字节经典 CAN 标准帧）。
 * @details 主循环中反复调用，到达反馈周期后保存一组数据，按
 *          0x304 → 0x305 → 0x306 → 0x307 → 0x308 → 0x309 → 0x301 顺序提交。
 *          每次最多提交一帧，空闲发送槽不足三个时返回 HAL_BUSY（留 2 槽给遥控帧）；
 *          依赖 FDCAN TX FIFO 模式且单帧提交，以保证 0x301 晚于 0x304~0x309 发出。
 *          上一组已发完但未到下一周期时直接返回 HAL_OK。
 *   - 0x304：D0~D3 为 Yaw 相对机械角（已折算到 [-π, π]，rad），D4~D7 为 Yaw 角速度（rad/s）；
 *   - 0x305：D0~D3 为 Accel_X，D4~D7 为 Accel_Y；
 *   - 0x306：D0~D3 为 Accel_Z，D4~D7 为 Gyro_X；
 *   - 0x307：D0~D3 为 Gyro_Y，D4~D7 为 Gyro_Z；
 *   - 0x308：D0~D3 为 Roll，D4~D7 为 Pitch；
 *   - 0x309：D0~D3 为 Yaw（连续多圈），D4~D7 为温度；
 *   - 0x301：D0 为协议版本（当前 1）；D1 为发送序号（0~255 回绕）；
 *            D2 的 bit0 为 Yaw 电机在线且有效，bit1 为原始六轴 IMU 有效，
 *            bit2 为姿态解算与温度有效，bit3~7 填 0；
 *            D3~D6 为云台运行时间（uint32_t，ms，大端）；D7 保留填 0。
 *   数据帧中的 float 为 IEEE-754 单精度小端；单位：加速度 m/s²，角速度 rad/s，角度 rad，温度 ℃。
 */
HAL_StatusTypeDef App_Data_Exchange_Send_Gimbal(void);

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

/**
 * @brief 解析底盘回传的 IMU、姿态及运行状态。
 *
 * 只处理 8 字节经典 CAN 标准数据帧。0x101 至 0x105 按顺序写入暂存区，收齐并在 0x106 校验版本通过后整块提交到 chassis_imu 和 chassis_status。
 *
 * @param Rx_Buffer drv_can 收到的帧头和 8 字节数据区。
 * @note 通过 CAN_Init 注册回调，接收滤波器应放行 0x101 至 0x106 标准帧。
 */
void App_Data_Exchange_Chassis_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer);

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_MAIN_CONTROLLER_APP_DATA_EXCHANGE_H */
