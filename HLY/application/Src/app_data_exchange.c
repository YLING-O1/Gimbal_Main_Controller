/**
 * @file app_data_exchange.c
 * @brief 通过 FDCAN3 转发遥控通道、分帧发送云台反馈并解析底盘回传数据。
 * @author YLING
 * @date 2026/12/20
 *
 * 主循环将 CH1 至 CH8 脉宽按大端字节序打包，并按周期保存和发送 Yaw 电机、IMU 及状态数据。
 * 接收中断回调解析 0x101 至 0x106 帧，更新 chassis_imu 和 chassis_status。
 */

#include "app_data_exchange.h"
#include "app_IMU.h"
#include "app_gimbal.h"
#include "app_motor.h"
#include "dvc_CRSF.h"
#include "drv_can.h"
#include "drv_math.h"
#include <string.h>
#include <math.h>

#define GIMBAL_PI               3.14159265f
#define GIMBAL_TWO_PI           6.28318531f
#define FEEDBACK_FRAME_NUM      7U
#define CHASSIS_DATA_FRAME_MASK 0x1FU  /* bit0~bit4 分别对应 0x101~0x105 */

static Struct_IMU_Data chassis_imu_staging = {0};
static uint8_t chassis_frame_mask = 0U;

volatile uint32_t last_chassis_rx_ms = 0U;
volatile bool chassis_rx_valid = false;

Struct_IMU_Data chassis_imu = {0};
Struct_Chassis_To_Gimbal_Status chassis_status = {0};

static const uint16_t feedback_id[FEEDBACK_FRAME_NUM] = {GIMBAL_TO_CHASSIS_YAW_MOTOR_ID,
                                                         GIMBAL_TO_CHASSIS_IMU_ACC_XY_ID,
                                                         GIMBAL_TO_CHASSIS_IMU_ACCZ_GX_ID,
                                                         GIMBAL_TO_CHASSIS_IMU_GYRO_YZ_ID,
                                                         GIMBAL_TO_CHASSIS_IMU_RP_ID,
                                                         GIMBAL_TO_CHASSIS_IMU_YAW_T_ID,
                                                         GIMBAL_TO_CHASSIS_STATUS_ID };
static uint8_t  feedback_buf[FEEDBACK_FRAME_NUM][GIMBAL_TO_CHASSIS_FRAME_SIZE];
static uint8_t  feedback_index = FEEDBACK_FRAME_NUM;   /* 等于 NUM 表示本轮已发完 */
static uint32_t feedback_last_ms = 0U;
static bool     feedback_started = false;
static uint8_t  feedback_seq = 0U;

/**
 * @brief 将两个浮点数打包到一帧数据中。
 *
 * 按本机字节序依次复制 a、b 各 4 字节，目标缓冲区须至少容纳 8 字节。
 */
static void Pack_Two_Float(uint8_t *dst, float a, float b)
{
    memcpy(&dst[0], &a, 4U);
    memcpy(&dst[4], &b, 4U);
}

/**
 * @brief 将有限角度折算到 [-π, π] 之间，非有限输入安全返回 0。
 */
static float Wrap_PI(float x)
{
    if (!isfinite(x))
    {
        return 0.0f;
    }

    x = fmodf(x, GIMBAL_TWO_PI);
    if (x > GIMBAL_PI)
    {
        x -= GIMBAL_TWO_PI;
    }
    else if (x < -GIMBAL_PI)
    {
        x += GIMBAL_TWO_PI;
    }
    return x;
}

/**
 * @brief 保存一组待分帧发送的云台反馈。
 *
 * 按零位、方向和传动比换算 Yaw 角度与角速度，并对 Yaw 及 IMU 各字段做合法性校验与异常置零，
 * 再打包数据帧（0x304~0x309）及状态帧（0x301）。
 */
static void Feedback_Snapshot(void)
{
    /* 1. Yaw 电机反馈：检查在线状态、传动比非零及计算结果有限，异常时置零 */
    const float yaw_dir   = Gimbal_Config.yaw_direction;
    const float yaw_zero  = Gimbal_Config.angle_zero_yaw_motor;
    const float yaw_ratio = Gimbal_Config.yaw_ratio;
    const float raw_angle = Gimbal_Yaw_Motor_Angle;
    const float raw_omega = Gimbal_Yaw_Motor_Omega;

    float yaw_angle = 0.0f;
    float yaw_omega = 0.0f;
    bool yaw_valid = false;

    if (Gimbal_Yaw_Motor.Motor_Status == Motor_Status_Enable &&
        isfinite(yaw_dir) &&
        isfinite(yaw_zero) &&
        isfinite(yaw_ratio) &&
        fabsf(yaw_ratio) > 1e-6f &&
        isfinite(raw_angle) &&
        isfinite(raw_omega))
    {
        const float calc_angle = yaw_dir * (raw_angle - yaw_zero) / yaw_ratio;
        const float calc_omega = yaw_dir * raw_omega / yaw_ratio;
        if (isfinite(calc_angle) && isfinite(calc_omega))
        {
            yaw_angle = Wrap_PI(calc_angle);
            yaw_omega = calc_omega;
            yaw_valid = true;
        }
    }

    /* 2. 云台 IMU 反馈：拷贝到局部变量后分级校验，异常置零（与底盘发送端一致） */
    Struct_IMU_Data imu = *Gimbal_Config.gimbal_imu;

    const bool read_valid = imu_ready && (imu_read_status == BMI088_OK);

    const bool imu_valid =
        read_valid &&
        isfinite(imu.Accel_X) &&
        isfinite(imu.Accel_Y) &&
        isfinite(imu.Accel_Z) &&
        isfinite(imu.Gyro_X) &&
        isfinite(imu.Gyro_Y) &&
        isfinite(imu.Gyro_Z);

    const bool attitude_valid =
        imu_valid &&
        gimbal_attitude_ready &&
        isfinite(imu.Roll) &&
        isfinite(imu.Pitch) &&
        isfinite(imu.Yaw);

    const bool temperature_valid = read_valid && isfinite(imu.temperature);
    const bool solved_valid = attitude_valid && temperature_valid;

    if (!imu_valid)
    {
        imu.Accel_X = 0.0f;
        imu.Accel_Y = 0.0f;
        imu.Accel_Z = 0.0f;
        imu.Gyro_X  = 0.0f;
        imu.Gyro_Y  = 0.0f;
        imu.Gyro_Z  = 0.0f;
    }

    if (!attitude_valid)
    {
        imu.Roll  = 0.0f;
        imu.Pitch = 0.0f;
        imu.Yaw   = 0.0f;
    }

    if (!temperature_valid)
    {
        imu.temperature = 0.0f;
    }

    /* 3. 打包数据帧 0x304~0x309 */
    Pack_Two_Float(feedback_buf[0], yaw_angle,   yaw_omega);
    Pack_Two_Float(feedback_buf[1], imu.Accel_X, imu.Accel_Y);
    Pack_Two_Float(feedback_buf[2], imu.Accel_Z, imu.Gyro_X);
    Pack_Two_Float(feedback_buf[3], imu.Gyro_Y,  imu.Gyro_Z);
    Pack_Two_Float(feedback_buf[4], imu.Roll,    imu.Pitch);
    Pack_Two_Float(feedback_buf[5], imu.Yaw,     imu.temperature);

    /* 4. 打包状态帧 0x301 */
    uint8_t *s = feedback_buf[6];
    uint8_t flags = 0U;
    if (yaw_valid)    flags |= (1U << 0);  /* bit0: Yaw 电机在线且数据有效 */
    if (imu_valid)    flags |= (1U << 1);  /* bit1: 原始六轴 IMU 数据有效 */
    if (solved_valid) flags |= (1U << 2);  /* bit2: 姿态解算与温度有效 */

    uint32_t now = HAL_GetTick();
    s[0] = GIMBAL_TO_CHASSIS_VERSION;
    s[1] = feedback_seq++;
    s[2] = flags;
    Math_Endian_Reverse_32_Copy(&now, &s[3]);   /* 大端，和 0x106 一致 */
    s[7] = 0U;
}

bool App_Data_Exchange_Get_Chassis_Snapshot(Struct_IMU_Data *imu_out,
                                            Struct_Chassis_To_Gimbal_Status *status_out)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uint32_t now_ms = HAL_GetTick();
    if (chassis_rx_valid && ((now_ms - last_chassis_rx_ms) >= CHASSIS_TO_GIMBAL_TIMEOUT_MS))
    {
        chassis_rx_valid = false;
    }

    const bool valid = chassis_rx_valid;
    if (valid)
    {
        if (imu_out != NULL)
        {
            *imu_out = chassis_imu;
        }
        if (status_out != NULL)
        {
            *status_out = chassis_status;
        }
    }

    __set_PRIMASK(primask);

    if (!valid)
    {
        if (imu_out != NULL)
        {
            memset(imu_out, 0, sizeof(*imu_out));
        }
        if (status_out != NULL)
        {
            memset(status_out, 0, sizeof(*status_out));
        }
    }

    return valid;
}

bool App_Data_Exchange_Is_Chassis_Timeout(void)
{
    return !App_Data_Exchange_Get_Chassis_Snapshot(NULL, NULL);
}

/**
 * @brief 启动云台与底盘之间的 FDCAN3 总线并注册底盘接收回调。
 *
 * 在 MX_FDCAN3_Init() 之后调用一次。先复位本模块收发状态，再通过 CAN_Init 启动总线。
 * 总线状态为 HAL_FDCAN_STATE_BUSY 时返回 HAL_OK，否则返回 HAL_ERROR。
 */
HAL_StatusTypeDef App_Data_Exchange_Init(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memset(&chassis_imu_staging, 0, sizeof(chassis_imu_staging));
    memset(&chassis_imu, 0, sizeof(chassis_imu));
    memset(&chassis_status, 0, sizeof(chassis_status));
    chassis_frame_mask = 0U;
    last_chassis_rx_ms = 0U;
    chassis_rx_valid   = false;
    feedback_index     = FEEDBACK_FRAME_NUM;
    feedback_last_ms   = 0U;
    feedback_started   = false;
    feedback_seq       = 0U;
    __set_PRIMASK(primask);

    CAN_Init(&hfdcan3, App_Data_Exchange_Chassis_Callback);

    if (HAL_FDCAN_GetState(&hfdcan3) != HAL_FDCAN_STATE_BUSY)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

/**
 * @brief 将 CH1 至 CH8 的遥控脉宽分两帧发送给底盘
 *
 * 按大端顺序写入每路脉宽（µs）。失控或总线未启动时返回错误，空闲发送槽少于两个时返回 HAL_BUSY。
 * 两帧分别入队，第二帧失败时第一帧可能已经发出。
 */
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

/**
 * @brief 分帧发送 Yaw 电机、云台 IMU 和运行状态。
 *
 * 主循环中反复调用，到达反馈周期后保存一组数据。每次最多提交一帧，空闲发送槽不足三个时返回 HAL_BUSY。
 * 数据入队成功后才转到下一帧。上一组已发完但未到下一周期时，直接返回 HAL_OK。
 */
HAL_StatusTypeDef App_Data_Exchange_Send_Gimbal(void)
{
    if (Gimbal_Config.gimbal_imu == NULL || HAL_FDCAN_GetState(&hfdcan3) != HAL_FDCAN_STATE_BUSY)
    {
        feedback_index = FEEDBACK_FRAME_NUM;           /* 总线异常时复位，避免恢复后续发旧缓存 */
        return HAL_ERROR;
    }

    if (feedback_index >= FEEDBACK_FRAME_NUM)          /* 上一轮已发完，等下一个周期 */
    {
        const uint32_t now = HAL_GetTick();
        if (feedback_started && ((now - feedback_last_ms) < GIMBAL_TO_CHASSIS_FEEDBACK_PERIOD_MS))
        {
            return HAL_OK;
        }
        feedback_last_ms = now;
        feedback_started = true;
        Feedback_Snapshot();                           /* 同一轮 7 帧用同一时刻的数据 */
        feedback_index = 0U;
    }

    /* 只在队列 3 个位置全空时塞 1 帧，始终留 2 个给遥控帧 */
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan3) < 3U)
    {
        return HAL_BUSY;
    }

    HAL_StatusTypeDef st = FDCAN_Send_Data(&hfdcan3, feedback_id[feedback_index],
                                           FDCAN_STANDARD_ID, feedback_buf[feedback_index]);
    if (st != HAL_OK)
    {
        feedback_index = FEEDBACK_FRAME_NUM;           /* 入队失败直接丢弃本轮残帧，等下周期重采 */
        return st;
    }

    feedback_index++;
    return HAL_OK;
}

/**
 * @brief 解析底盘回传的 IMU、姿态及运行状态
 *
 * 只处理 8 字节经典 CAN 标准数据帧。0x101 至 0x105 按顺序写入暂存区，收齐并在 0x106 校验版本通过后整块提交到 chassis_imu 和 chassis_status。
 */
void App_Data_Exchange_Chassis_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer)
{
    if (Rx_Buffer == NULL || Rx_Buffer->Header.IdType != FDCAN_STANDARD_ID ||
        Rx_Buffer->Header.RxFrameType != FDCAN_DATA_FRAME ||
        Rx_Buffer->Header.FDFormat != FDCAN_CLASSIC_CAN ||
        Rx_Buffer->Header.DataLength != FDCAN_DLC_BYTES_8)
    {
        return;
    }

    const uint32_t id = Rx_Buffer->Header.Identifier;
    
    if (id < 0x101U || id > 0x10FU)
    {
        return;
    }

    if (id <= 0x105U)
    {
        Float_Uint_TypeDef value_0 = {0};
        Float_Uint_TypeDef value_1 = {0};
        memcpy(value_0.b, &Rx_Buffer->Rx_Data[0], sizeof(value_0.b));
        memcpy(value_1.b, &Rx_Buffer->Rx_Data[4], sizeof(value_1.b));

        /* 任一浮点非法（NaN/Inf），丢弃本组数据 */
        if (!isfinite(value_0.f) || !isfinite(value_1.f))
        {
            chassis_frame_mask = 0U;
            return;
        }
        switch (id)
        {
        case 0x101U:
            /* 0x101 是每组第一帧，重置位图，防止拼入上一轮残留帧 */
            chassis_imu_staging.Accel_X = value_0.f;
            chassis_imu_staging.Accel_Y = value_1.f;
            chassis_frame_mask = 0x01U;
            break;
        case 0x102U:
            if (chassis_frame_mask != 0x01U)
            {
                chassis_frame_mask = 0U;
                return;
            }
            chassis_imu_staging.Accel_Z = value_0.f;
            chassis_imu_staging.Gyro_X  = value_1.f;
            chassis_frame_mask = 0x03U;
            break;
        case 0x103U:
            if (chassis_frame_mask != 0x03U)
            {
                chassis_frame_mask = 0U;
                return;
            }
            chassis_imu_staging.Gyro_Y = value_0.f;
            chassis_imu_staging.Gyro_Z = value_1.f;
            chassis_frame_mask = 0x07U;
            break;
        case 0x104U:
            if (chassis_frame_mask != 0x07U)
            {
                chassis_frame_mask = 0U;
                return;
            }
            chassis_imu_staging.Roll  = value_0.f;
            chassis_imu_staging.Pitch = value_1.f;
            chassis_frame_mask = 0x0FU;
            break;
        case 0x105U:
            if (chassis_frame_mask != 0x0FU)
            {
                chassis_frame_mask = 0U;
                return;
            }
            chassis_imu_staging.Yaw         = value_0.f;
            chassis_imu_staging.temperature = value_1.f;
            chassis_frame_mask = 0x1FU;
            break;
        default:
            break;
        }
        return;
    }

    if (id == 0x106U)
    {
        const uint8_t version = Rx_Buffer->Rx_Data[0];

        /* 协议版本不符或 0x101~0x105 未收齐，丢弃本组不提交 */
        if (version != CHASSIS_TO_GIMBAL_VERSION ||
            chassis_frame_mask != CHASSIS_DATA_FRAME_MASK)
        {
            chassis_frame_mask = 0U;
            return;
        }

        Struct_Chassis_To_Gimbal_Status next_status = {0};
        const uint8_t flags = Rx_Buffer->Rx_Data[2];
        next_status.version      = version;
        next_status.sequence     = Rx_Buffer->Rx_Data[1];
        next_status.imu_valid    = (flags & (1U << 0)) != 0U;
        next_status.solved_valid = (flags & (1U << 1)) != 0U;
        Math_Endian_Reverse_32_Copy(&Rx_Buffer->Rx_Data[3], &next_status.uptime_ms);

        /* 整块提交，并刷新本地接收时间戳 */
        chassis_imu        = chassis_imu_staging;
        chassis_status     = next_status;
        last_chassis_rx_ms = HAL_GetTick();
        chassis_rx_valid   = true;
        chassis_frame_mask = 0U;
    }
}
