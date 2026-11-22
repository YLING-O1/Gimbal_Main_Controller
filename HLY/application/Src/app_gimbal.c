/**
 * @file app_gimbal.c
 * @brief 云台反馈处理、周期计算与停机处理的应用层实现。
 * @author YLING
 * @date 2026/11/20
 *
 * 维护双轴云台的反馈与控制状态，提供停机、恢复前的目标同步和模式请求处理。
 */


#include "alg_gimbal_with_IMU.h"
#include "alg_gimbal_stabilization.h"
#include "alg_rotation_matrix.h"
#include "app_IMU.h"
#include "app_gimbal.h"
#include "app_motor.h"


Struct_App_Gimbal_Control_Config Gimbal_Config = {0};
Struct_Gimbal_Motor_State Gimbal_Motor_State = {0};
Struct_Gimbal_Controller Gimbal_Control = {0};
Struct_Gimbal_Stabilization Gimbal_Stabilizer = {0};
Struct_Gimbal_Comp_Torque gravity_torque = {0};
Struct_Gimbal_Gravity_General_Config Gravity_Config = {0};
Struct_Gimbal_Resist_Low_Config Yaw_Resist_Config = {0};
Struct_Gimbal_Resist_Low_Config Pitch_Resist_Config = {0};

Struct_Gimbal_RC_Input rc_input = {0};

Struct_BMI088_Data Gimbal_BMI088_Data = {0};
static volatile Enum_BMI088_Status imu_read_status = BMI088_NOT_INITIALIZED;

static bool imu_ready = false;     /* BMI088 是否初始化成功 */
static bool heater_running = 0;
static uint32_t last_read_ms = 0U; /* 上次读取时间，单位 ms */

float yaw_joint_torque_per_amp = 0.0f;/* Yaw 关节有效扭矩/电流系数，单位 N·m/A。 */
float pitch_joint_torque_per_amp = 0.0f;/* Pitch 关节有效扭矩/电流系数，单位 N·m/A。 */


void App_Calculate_Encoder_Motor(Struct_App_Gimbal_Control_Config *config, Struct_Gimbal_Motor_State *motor_state)
{
    config->gimbal_encoder->Yaw = config->yaw_direction * (Gimbal_Yaw_Motor_Angle - config->angle_zero_yaw_motor)
                                 / config->yaw_ratio;
    config->gimbal_encoder->Pitch = config->pitch_direction * (Gimbal_Pitch_Motor_Angle - config->angle_zero_pitch_motor)
                                   / config->pitch_ratio;

    motor_state->yaw_angle = config->gimbal_encoder->Yaw;
    motor_state->pitch_angle = config->gimbal_encoder->Pitch;
}

void App_Gimbal_Init(void)
{
    Gimbal_Controller_Init(&Gimbal_Control);

    imu_ready = App_IMU_Init(80.0f, 20.0f, 0.0f, 40.0f);  /* 目标温度 40 ℃，内部已初始化 BMI088 */
    heater_running = imu_ready;
    last_read_ms = HAL_GetTick();

    // /* 只想读取，不需要恒温 */
    // imu_read_status = BMI088_Init();
    // imu_ready = (imu_read_status == BMI088_OK);
    // last_read_ms = HAL_GetTick();

    Gimbal_Control.PID_Yaw_Angle = Gimbal_Yaw_Motor.PID_Angle;
    Gimbal_Control.PID_Yaw_Speed = Gimbal_Yaw_Motor.PID_Omega;
    Gimbal_Control.PID_Pitch_Angle = Gimbal_Pitch_Motor.PID_Angle;
    Gimbal_Control.PID_Pitch_Speed = Gimbal_Pitch_Motor.PID_Omega;

    Gimbal_Config.yaw_direction = 1.0f;
    Gimbal_Config.pitch_direction = 1.0f;
    Gimbal_Config.yaw_ratio = 1.0f;
    Gimbal_Config.pitch_ratio = 1.0f;

    /* Yaw 关节有效扭矩/电流系数，单位 N·m/A */
    yaw_joint_torque_per_amp = 0.6647f;
    /* Pitch 关节有效扭矩/电流系数，单位 N·m/A */
    pitch_joint_torque_per_amp = 0.6647f;

    /*
     * 示例按 1 ms 控制周期。
     * 四个 0 暂时关闭遥控器、鼠标输入；
     * 接入操作输入时，换成实际的 kx1、kx2、ky1、ky2。
     */
    Gimbal_Stabilization_Init(&Gimbal_Stabilizer, 0.0f, 0.0f, 0.0f, 0.0f, 0.001f);
    Gimbal_Stabilization_Set_Input_Deadband(&Gimbal_Stabilizer, 10.0f, 0.0f);

    /* 两轴允许的最大参考角速度，单位 rad/s，均填正数。 */
    Gimbal_Stabilization_Set_Rate_Limits(&Gimbal_Stabilizer, 0.0f, 0.0f);

    /* 相对机械零位的允许角度范围，单位 rad。1U 表示启用限位。 */
    Gimbal_Stabilization_Set_Yaw_Angle_Limit(&Gimbal_Stabilizer, 0.0f, 0.0f, 1U);
    Gimbal_Stabilization_Set_Pitch_Angle_Limit(&Gimbal_Stabilizer, 1.75f, 2.30f, 1U);

    /* 保持当前初始化使用的默认模式。 */
    Gimbal_Stabilization_Set_Mode(&Gimbal_Stabilizer, Gimbal_Stabilization_Mode_BASIC);

    /* 质量为零时，一般重力补偿输出零扭矩。其余成员自动初始化为零。 */
    Gravity_Config.mass = 0.0f;

    /* 阻力幅值为零；阈值填正数，使配置满足接口要求。 */
    Yaw_Resist_Config.constant_torque = 0.0f;   /* N·m */
    Yaw_Resist_Config.cont_threshold  = 1.0f;  /* rad/s，仅用于零补偿配置 */

    Pitch_Resist_Config.constant_torque = 0.0f;
    Pitch_Resist_Config.cont_threshold  = 1.0f;

    // Gimbal_Stabilization_Sync_Target(&Gimbal_Stabilizer, &Gimbal_Motor_State);
}

/**
 * @brief 更新云台反馈、自稳参考值并计算两轴控制电流
 * @param rc_input 本周期遥控器、鼠标输入
 * @param dt 本周期时长，单位 s，必须为有效正数
 * @return 1 表示完成计算，0 表示自稳更新失败
 */
uint8_t App_Gimbal_TIM_TIM_PeriodElapsedCallback(const Struct_Gimbal_RC_Input *rc_input, float dt)
{
    /* 默认清零，防止本周期失败或关闭补偿时沿用旧值 */
    Gimbal_Control.Yaw_Output_Current = 0.0f;
    Gimbal_Control.Pitch_Output_Current = 0.0f;

    Gimbal_Control.Yaw_Feedforward_Omega = 0.0f;
    Gimbal_Control.Pitch_Feedforward_Omega = 0.0f;
    Gimbal_Control.Yaw_Feedforward_Current = 0.0f;
    Gimbal_Control.Pitch_Feedforward_Current = 0.0f;

    /* 维护恒温,温控故障时停止加热,但仍可继续读取传感器 */
    if (heater_running && !App_IMU_Update())
    {
        App_IMU_Stop();
        heater_running = false;
    }

    /* 每 10 ms 读取一次全部七个值 */
    uint32_t now_ms = HAL_GetTick();

    if (imu_ready && (uint32_t)(now_ms - last_read_ms) >= 10U)
    {
        last_read_ms = now_ms;
        imu_read_status = BMI088_Read(&Gimbal_BMI088_Data);
    }

    if (imu_read_status == BMI088_OK)
    {
        BMI088_Read_Timed(&Gimbal_BMI088_Data, 10U);
        Gimbal_Config.gimbal_imu->Gyro_X = Gimbal_BMI088_Data.gyro_x_rad_s;
        Gimbal_Config.gimbal_imu->Gyro_Y = Gimbal_BMI088_Data.gyro_y_rad_s;
        Gimbal_Config.gimbal_imu->Gyro_Z = Gimbal_BMI088_Data.gyro_z_rad_s;
        Gimbal_Config.gimbal_imu->Accel_X = Gimbal_BMI088_Data.accel_x_m_s2;
        Gimbal_Config.gimbal_imu->Accel_Y = Gimbal_BMI088_Data.accel_y_m_s2;
        Gimbal_Config.gimbal_imu->Accel_Z = Gimbal_BMI088_Data.accel_z_m_s2;
        Gimbal_Config.gimbal_imu->temperature = Gimbal_BMI088_Data.temperature_c;
    }

    // /* 只想读取，不需要恒温 */
    // uint32_t now_ms = HAL_GetTick();
    //
    // if (imu_ready && (uint32_t)(now_ms - last_read_ms) >= 10U)
    // {
    //     last_read_ms = now_ms;
    //     imu_read_status = BMI088_Read(&Gimbal_BMI088_Data);
    //
    //     if (imu_read_status == BMI088_OK)
    //     {
    //         BMI088_Read_Timed(&Gimbal_BMI088_Data, 10U);
    //         Gimbal_Config.gimbal_imu->Gyro_X = Gimbal_BMI088_Data.gyro_x_rad_s;
    //         Gimbal_Config.gimbal_imu->Gyro_Y = Gimbal_BMI088_Data.gyro_y_rad_s;
    //         Gimbal_Config.gimbal_imu->Gyro_Z = Gimbal_BMI088_Data.gyro_z_rad_s;
    //         Gimbal_Config.gimbal_imu->Accel_X = Gimbal_BMI088_Data.accel_x_m_s2;
    //         Gimbal_Config.gimbal_imu->Accel_Y = Gimbal_BMI088_Data.accel_y_m_s2;
    //         Gimbal_Config.gimbal_imu->Accel_Z = Gimbal_BMI088_Data.accel_z_m_s2;
    //         Gimbal_Config.gimbal_imu->temperature = Gimbal_BMI088_Data.temperature_c;
    //     }
    // }


    // Gimbal_Config.gimbal_encoder->Yaw = RS05_Get_Now_Angle(Gimbal_Yaw_Motor.Gimbal_Motor);
    // Gimbal_Config.gimbal_encoder->Pitch = RS05_Get_Now_Angle(Gimbal_Pitch_Motor.Gimbal_Motor);

    /* 1. 编码器反馈转换为当前机械角 alpha、beta。 */
    App_Calculate_Encoder_Motor(&Gimbal_Config, &Gimbal_Motor_State);

    /* 2. 双 IMU 解耦，直接更新两个速度环的反馈来源。 */
    Calculate_Gimbal_Motor_Omega(Gimbal_Config.chassis_imu, Gimbal_Config.gimbal_imu, Gimbal_Config.gimbal_encoder,
                                 &Gimbal_Control.Yaw_Now_Omega, &Gimbal_Control.Pitch_Now_Omega);

    /* 3. 生成本周期的目标机械角、速度前馈。 */
    if (!Gimbal_Stabilization_Update(&Gimbal_Stabilizer, rc_input, Gimbal_Config.chassis_imu,
                                     &Gimbal_Motor_State, dt))
    {
        return 0U;
    }

    /* 4. 将自稳输出的最终参考速度写入速度前馈。 */
    Gimbal_Control.Yaw_Feedforward_Omega = Gimbal_Stabilizer.output.yaw_ff_omega;

    Gimbal_Control.Pitch_Feedforward_Omega = Gimbal_Stabilizer.output.pitch_ff_omega;

    /* 5. 力补偿,暂未接入时，电流前馈保持函数开头设置的 0。*/
    /* 重力补偿，输出单位 N*m。 */
    Calculate_Gimbal_General_Gravity_Comp(Gimbal_Config.chassis_imu, Gimbal_Config.gimbal_encoder,
                                          &Gravity_Config, &gravity_torque);

    /* 阻力补偿，使用自稳模块生成的最终参考角速度。 */
    float yaw_resist_torque = Calculate_Gimbal_Axis_Resist_Low(Gimbal_Stabilizer.output.yaw_ff_omega,
                                                               &Yaw_Resist_Config);
    float pitch_resist_torque = Calculate_Gimbal_Axis_Resist_Low(Gimbal_Stabilizer.output.pitch_ff_omega,
                                                                 &Pitch_Resist_Config);

    /* 每轴合成模型补偿扭矩。 */
    float yaw_comp_torque = gravity_torque.yaw_torque + yaw_resist_torque;
    float pitch_comp_torque = gravity_torque.pitch_torque + pitch_resist_torque;

    /* 模型扭矩转换为模型正方向下的等效电流，单位 A。 */
    Gimbal_Control.Yaw_Feedforward_Current = yaw_comp_torque / yaw_joint_torque_per_amp;
    Gimbal_Control.Pitch_Feedforward_Current = pitch_comp_torque / pitch_joint_torque_per_amp;


    /* 6. 四个 PID 使用与本周期一致的时间间隔。 */
    Gimbal_Control.PID_Yaw_Angle.D_T = dt;
    Gimbal_Control.PID_Yaw_Speed.D_T = dt;
    Gimbal_Control.PID_Pitch_Angle.D_T = dt;
    Gimbal_Control.PID_Pitch_Speed.D_T = dt;

    /* 7. 传入目标机械角和当前机械角，执行串级闭环。 */
    Gimbal_Control_Loop(&Gimbal_Control,
                        Gimbal_Stabilizer.output.yaw_target_angle,
                        Gimbal_Stabilizer.output.pitch_target_angle,
                        Gimbal_Motor_State.yaw_angle,
                        Gimbal_Motor_State.pitch_angle);

    return 1U;
}

/* 上电默认禁止输出。 */

uint8_t gimbal_output_blocked = 1U;

void App_Gimbal_Reset_PIDs(void)
{
    PID_Reset(&Gimbal_Control.PID_Yaw_Angle);
    PID_Reset(&Gimbal_Control.PID_Yaw_Speed);
    PID_Reset(&Gimbal_Control.PID_Pitch_Angle);
    PID_Reset(&Gimbal_Control.PID_Pitch_Speed);
}

void App_Gimbal_Disable(void)
{
    gimbal_output_blocked = 1U;

    /* 两轴独立处理：一轴未绑定，也要尝试停止另一轴。 */
    if (Gimbal_Yaw_Motor.Gimbal_Motor != NULL) {
        RS05_Motor_Stop(&hfdcan2, Gimbal_Yaw_Motor.Gimbal_Motor);
    }
    if (Gimbal_Pitch_Motor.Gimbal_Motor != NULL) {
        RS05_Motor_Stop(&hfdcan2, Gimbal_Pitch_Motor.Gimbal_Motor);
    }

    App_Gimbal_Reset_PIDs();

    Gimbal_Control.Yaw_Feedforward_Omega     = 0.0f;
    Gimbal_Control.Pitch_Feedforward_Omega   = 0.0f;
    Gimbal_Control.Yaw_Feedforward_Current   = 0.0f;
    Gimbal_Control.Pitch_Feedforward_Current = 0.0f;
    Gimbal_Control.Yaw_Output_Current        = 0.0f;
    Gimbal_Control.Pitch_Output_Current      = 0.0f;

    Gimbal_Stabilization_Invalidate_Target(&Gimbal_Stabilizer);
}

/**
 * @brief 在输出已禁止、两轴已确认停机时，将目标同步到当前机械角。
 * @param motor_state 本次反馈快照，机械角单位为 rad。
 * @param feedback_fresh 两轴编码器和所需 IMU 的反馈均有效且未超时。
 * @param stop_confirmed 两轴均已确认停机。
 * @return 1 表示本次同步成功；0 表示未完成同步。
 */
uint8_t App_Gimbal_Prepare_Recovery(const Struct_Gimbal_Motor_State *motor_state,
                                    uint8_t feedback_fresh,
                                    uint8_t stop_confirmed)
{
    if (!gimbal_output_blocked || !stop_confirmed)
    {
        return 0U;
    }

    /* 先清旧标志，避免把上一次的同步成功误认为本次成功。 */
    Gimbal_Stabilization_Invalidate_Target(&Gimbal_Stabilizer);

    if (!feedback_fresh || motor_state == NULL ||
        !isfinite(motor_state->yaw_angle) ||
        !isfinite(motor_state->pitch_angle))
    {
        return 0U;
    }

    App_Gimbal_Reset_PIDs();
    Gimbal_Stabilization_Sync_Target(&Gimbal_Stabilizer, motor_state);

    return Gimbal_Stabilizer.target_synced ? 1U : 0U;
}

/* 仅当 gimbal_mode_pending 为 1 时，gimbal_pending_mode 才有效。 */
static uint8_t gimbal_mode_pending = 0U;
static Enum_Gimbal_Stabilization_Mode gimbal_pending_mode;

/**
 * @brief 在停机状态下登记模式请求，不改变当前运行模式
 * @return 1 表示请求已接受或已经处于该模式；0 表示请求被拒绝
 */
uint8_t App_Gimbal_Request_Mode(Enum_Gimbal_Stabilization_Mode requested_mode, uint8_t stop_confirmed)
{
    /* 新请求取代旧请求；若新请求无效，不遗留旧请求。 */
    gimbal_mode_pending = 0U;

    if (!gimbal_output_blocked || !stop_confirmed)
    {
        return 0U;
    }

    if (requested_mode != Gimbal_Stabilization_Mode_BASIC &&
        requested_mode != Gimbal_Stabilization_Mode_LINE_OF_SIGHT)
    {
        return 0U;
    }

    if (requested_mode == Gimbal_Stabilizer.config.stabilization_mode)
    {
        return 1U;  /* 模式没变，不清 PID，也不打断已有同步。 */
    }

    gimbal_pending_mode = requested_mode;
    gimbal_mode_pending = 1U;
    return 1U;
}
