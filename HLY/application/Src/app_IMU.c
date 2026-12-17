/**
* @file app_IMU.c
 * @brief BMI088 加热电阻恒温控制与云台六轴姿态解算的应用层入口。
 * @author YLING
 * @date 2026/11/20
 */
#include "app_IMU.h"
#include "app_gimbal.h"
#include <math.h>
#include "stm32g4xx_hal.h"

/* app_IMU.h 注释中实测的三轴角速度静止零偏（单位 rad/s） */
#define BMI088_GYRO_BIAS_X   (-0.002448f)
#define BMI088_GYRO_BIAS_Y   (-0.001605f)
#define BMI088_GYRO_BIAS_Z   ( 0.001793f)

/* Mahony 六轴互补滤波增益 */
#define MAHONY_TWO_KP        (2.0f * 0.5f)
#define MAHONY_TWO_KI        (2.0f * 0.005f)

Struct_BMI088_Data Gimbal_BMI088_Data = {0};
bool gimbal_attitude_ready = false;

bool imu_ready = false;     /* BMI088 是否初始化成功 */
bool heater_running = false;
uint32_t last_read_ms = 0U; /* 上次读取时间，单位 ms */
Enum_BMI088_Status imu_read_status = BMI088_NOT_INITIALIZED;

/* 四元数与多圈 Yaw 解缠状态 */
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
static float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f;
static uint8_t ahrs_inited = 0U;
static float prev_single_yaw = 0.0f;
static int32_t yaw_round_count = 0;

/**
 * @brief 读取 imu->Gyro_X/Y/Z 和 Accel_X/Y/Z，解算欧拉角并写回 imu->Roll/Pitch/Yaw
 * @note  imu->Yaw 已做跨 ±pi 连续多圈累加，可直接用于小陀螺无界角度环
 */
static void App_IMU_Solve_Attitude(Struct_IMU_Data *imu, float dt)
{
    float gx = imu->Gyro_X,  gy = imu->Gyro_Y,  gz = imu->Gyro_Z;
    float ax = imu->Accel_X, ay = imu->Accel_Y, az = imu->Accel_Z;
    float norm = sqrtf(ax * ax + ay * ay + az * az);

    /* 首帧利用重力方向快速对齐初始 Roll / Pitch */
    if (ahrs_inited == 0U)
    {
        if (norm > 1.0f)
        {
            float roll0  = atan2f(ay, az);
            float pitch0 = atan2f(-ax, sqrtf(ay * ay + az * az));
            float cr = cosf(0.5f * roll0),  sr = sinf(0.5f * roll0);
            float cp = cosf(0.5f * pitch0), sp = sinf(0.5f * pitch0);
            q0 =  cp * cr;
            q1 =  cp * sr;
            q2 =  sp * cr;
            q3 = -sp * sr;
        }
        prev_single_yaw = 0.0f;
        yaw_round_count = 0;
        ahrs_inited = 1U;
    }

    /* 加速度幅值接近 1g 时修正水平姿态误差 */
    if ((norm > 6.0f) && (norm < 14.0f))
    {
        float inv_norm = 1.0f / norm;
        ax *= inv_norm;
        ay *= inv_norm;
        az *= inv_norm;

        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        float ex = (ay * vz - az * vy);
        float ey = (az * vx - ax * vz);
        float ez = (ax * vy - ay * vx);

        integralFBx += MAHONY_TWO_KI * ex * dt;
        integralFBy += MAHONY_TWO_KI * ey * dt;
        integralFBz += MAHONY_TWO_KI * ez * dt;

        gx += MAHONY_TWO_KP * ex + integralFBx;
        gy += MAHONY_TWO_KP * ey + integralFBy;
        gz += MAHONY_TWO_KP * ez + integralFBz;
    }

    /* 四元数更新与归一化 */
    float half_dt = 0.5f * dt;
    float qa = q0, qb = q1, qc = q2;
    q0 += (-qb * gx - qc * gy - q3 * gz) * half_dt;
    q1 += ( qa * gx + qc * gz - q3 * gy) * half_dt;
    q2 += ( qa * gy - qb * gz + q3 * gx) * half_dt;
    q3 += ( qa * gz + qb * gy - qc * gx) * half_dt;

    float q_norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (q_norm > 0.0f)
    {
        float inv_q = 1.0f / q_norm;
        q0 *= inv_q;
        q1 *= inv_q;
        q2 *= inv_q;
        q3 *= inv_q;
    }

    /* 提取欧拉角 */
    float sin_p = 2.0f * (q0 * q2 - q1 * q3);
    if (sin_p > 1.0f)  sin_p = 1.0f;
    if (sin_p < -1.0f) sin_p = -1.0f;

    imu->Pitch = asinf(sin_p);
    imu->Roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);

    /* 单圈 [-pi, pi] 解缠为连续多圈绝对 Yaw 角 */
    float single_yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3);
    float delta_yaw = single_yaw - prev_single_yaw;
    if (delta_yaw > 3.14159265f)
    {
        yaw_round_count--;
    }
    else if (delta_yaw < -3.14159265f)
    {
        yaw_round_count++;
    }
    prev_single_yaw = single_yaw;

    imu->Yaw = single_yaw + (float)yaw_round_count * 6.28318531f;
    gimbal_attitude_ready = true;
}

/**
 * @brief 初始化恒温控制
 *
 * @param[in] kp 比例增益（‰/℃），按当前温差（目标温度减去实测温度）调节加热占空比
 * @param[in] ki 积分增益（‰/(℃·s)），按温差的时间积分调节占空比，取 0 时关闭积分项
 * @param[in] kd 微分增益（‰·s/℃），按温差的变化率调节占空比，取 0 时关闭微分项
 * @param[in] target_c 目标温度（℃），有效范围为 -40 至 84，含两端点
 * @return 初始化成功返回 true，参数或硬件初始化失败返回 false
 * @note GPIO、SPI1 和 HRTIM1 须先初始化；从允许系统节拍运行的前台调用
 */
void App_IMU_Init(float kp, float ki, float kd, float target_c)
{
    imu_ready = BMI088_Heater_Init(kp, ki, kd, target_c);
    heater_running = imu_ready;
    last_read_ms = HAL_GetTick();

    q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
    integralFBx = 0.0f; integralFBy = 0.0f; integralFBz = 0.0f;
    ahrs_inited = 0U;
    prev_single_yaw = 0.0f;
    yaw_round_count = 0;
    gimbal_attitude_ready = false;
}

/**
 * @brief 在前台更新恒温控制。
 * @return 控制正常返回 true，未启动或本次更新失败返回 false。
 */
bool App_IMU_Update(void)
{
    return BMI088_Heater_Update();
}

/**
 * @brief 停止恒温控制并关闭加热电阻。
 */
void App_IMU_Stop(void)
{
    BMI088_Heater_Stop();
}

void App_IMU_Data_Processing(void)
{
    if (Gimbal_Config.gimbal_imu == NULL)
    {
        return;
    }

    /* 维护恒温,温控故障时停止加热,但仍可继续读取传感器 */
    if (heater_running && !App_IMU_Update())
    {
        App_IMU_Stop();
        heater_running = false;
    }

    /* 每 2 ms 读取一次并更新姿态解算 */
    uint32_t now_ms = HAL_GetTick();
    uint32_t elapsed_ms = now_ms - last_read_ms;

    if (imu_ready && (elapsed_ms >= 2U))
    {
        last_read_ms = now_ms;
        imu_read_status = BMI088_Read(&Gimbal_BMI088_Data);

        if (imu_read_status == BMI088_OK)
        {
            Gimbal_Config.gimbal_imu->Gyro_X = Gimbal_BMI088_Data.gyro_x_rad_s - BMI088_GYRO_BIAS_X;
            Gimbal_Config.gimbal_imu->Gyro_Y = Gimbal_BMI088_Data.gyro_y_rad_s - BMI088_GYRO_BIAS_Y;
            Gimbal_Config.gimbal_imu->Gyro_Z = Gimbal_BMI088_Data.gyro_z_rad_s - BMI088_GYRO_BIAS_Z;
            Gimbal_Config.gimbal_imu->Accel_X = Gimbal_BMI088_Data.accel_x_m_s2;
            Gimbal_Config.gimbal_imu->Accel_Y = Gimbal_BMI088_Data.accel_y_m_s2;
            Gimbal_Config.gimbal_imu->Accel_Z = Gimbal_BMI088_Data.accel_z_m_s2;
            Gimbal_Config.gimbal_imu->temperature = Gimbal_BMI088_Data.temperature_c;

            float dt = (float)elapsed_ms * 0.001f;
            if (dt > 0.05f)
            {
                dt = 0.002f;
            }
            App_IMU_Solve_Attitude(Gimbal_Config.gimbal_imu, dt);
        }
    }
}
