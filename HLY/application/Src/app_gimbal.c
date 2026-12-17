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
#include "alg_PID.h"
#include "alg_rotation_matrix.h"
#include "app_data_exchange.h"
#include "app_IMU.h"
#include "app_gimbal.h"
#include "app_motor.h"
#include "app_remote_control.h"
#include "dvc_CRSF.h"

static Struct_IMU_Data gimbal_imu_instance = {0};
static Struct_Gimbal_Encoder_Data gimbal_encoder_instance = {0};
static float   yaw_world_target_angle  = 0.0f;
static uint8_t yaw_world_target_synced = 0U;

Struct_App_Gimbal_Control_Config Gimbal_Config = {0};
Struct_Gimbal_Motor_State Gimbal_Motor_State = {0};
Struct_Gimbal_Controller Gimbal_Control = {0};
Struct_Gimbal_Stabilization Gimbal_Stabilizer = {0};
Struct_Gimbal_Comp_Torque gravity_torque = {0};
Struct_Gimbal_Gravity_General_Config Gravity_Config = {0};
Struct_Gimbal_Resist_Low_Config Yaw_Resist_Config = {0};
Struct_Gimbal_Resist_Low_Config Pitch_Resist_Config = {0};

Struct_Gimbal_RC_Input rc_input = {0};

float yaw_joint_torque_per_amp = 0.0f;/* Yaw 关节有效扭矩/电流系数，单位 N·m/A。 */
float pitch_joint_torque_per_amp = 0.0f;/* Pitch 关节有效扭矩/电流系数，单位 N·m/A。 */

void App_Calculate_Encoder_Motor(Struct_App_Gimbal_Control_Config *config, Struct_Gimbal_Motor_State *motor_state)
{
    config->gimbal_encoder->Yaw = config->yaw_direction * (Gimbal_Yaw_Motor_Angle - config->angle_zero_yaw_motor)
                                 / config->yaw_ratio;
    config->gimbal_encoder->Pitch = config->pitch_direction * (Gimbal_Pitch_Motor_Angle -
                                    config->angle_zero_pitch_motor)
                                   / config->pitch_ratio;

    motor_state->yaw_angle = config->gimbal_encoder->Yaw;
    motor_state->pitch_angle = config->gimbal_encoder->Pitch;
}

void App_Gimbal_Init(void)
{
    /* 先绑定三个指针，后面 App_IMU_Data_Processing 才能安全写 Gimbal_Config.gimbal_imu->... */
    Gimbal_Config.gimbal_imu     = &gimbal_imu_instance;
    Gimbal_Config.chassis_imu    = &chassis_imu; /* 来自 app_data_exchange.h */
    Gimbal_Config.gimbal_encoder = &gimbal_encoder_instance;

    CAN_Init(&hfdcan3, App_Data_Exchange_Chassis_Callback);
    App_IMU_Init(80.0f, 20.0f, 0.0f, 40.0f);

    Gimbal_Controller_Init(&Gimbal_Control);

    /* ================= 自稳专用串级 PID（与手动模式电机 PID 独立） ================= */

    /* Yaw 外环（角度环）：输入 rad -> 输出目标角速度 rad/s
     * 先保持 K_P = 0.0f，等速度环和方向调好后再逐步加到 8.0f ~ 20.0f */
    PID_Init(&Gimbal_Control.PID_Yaw_Angle,
             8.0f, 0.0f, 0.0f, 0.0f,                         /* K_P, K_I, K_D, K_F */
             0.5f, 10.0f,                                    /* I_Out_Max, Out_Max (rad/s) */
             0.001f, 0.0f,                                   /* D_T (s), Dead_Zone (rad) */
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,
             PID_D_First_Enable);

    /* Yaw 内环（速度环）：输入 rad/s -> 输出电流 A
     * 查方向时先用 K_P = 0.2f、Out_Max = 2.0f A；确认负反馈后再放开 Out_Max 到 8.0f~10.0f A 并调 K_P / K_I */
    PID_Init(&Gimbal_Control.PID_Yaw_Speed,
             2.0f, 5.0f, 0.0f, 0.0f,                         /* K_P, K_I, K_D, K_F */
             2.0f, 8.0f,                                     /* I_Out_Max (A), Out_Max (A) */
             0.001f, 0.0f,                                   /* D_T (s), Dead_Zone (rad/s) */
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,
             PID_D_First_Enable);

    /* Pitch 外环（角度环）：输入 rad -> 输出目标角速度 rad/s
     * 先保持 K_P = 0.0f，等速度环和方向调好后再逐步加到 5.0f ~ 15.0f */
    PID_Init(&Gimbal_Control.PID_Pitch_Angle,
             0.0f, 0.0f, 0.0f, 0.0f,                         /* K_P, K_I, K_D, K_F */
             0.3f, 5.0f,                                     /* I_Out_Max, Out_Max (rad/s) */
             0.001f, 0.0f,                                   /* D_T (s), Dead_Zone (rad) */
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,
             PID_D_First_Enable);

    /* Pitch 内环（速度环）：输入 rad/s -> 输出电流 A
     * 查方向时先用 K_P = 0.2f、Out_Max = 2.0f A；确认负反馈后再放开 Out_Max 到 4.0f~6.0f A 并调 K_P / K_I */
    PID_Init(&Gimbal_Control.PID_Pitch_Speed,
             0.2f, 0.0f, 0.0f, 0.0f,                         /* K_P, K_I, K_D, K_F */
             2.0f, 2.0f,                                     /* I_Out_Max (A), Out_Max (A) */
             0.001f, 0.0f,                                   /* D_T (s), Dead_Zone (rad/s) */
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,
             PID_D_First_Enable);

    //方向对了（负反馈）：手能明显感觉到电机在往右回顶，松手后云台会自己拉回原位。
    //方向反了（正反馈）：一碰云台（甚至刚上电没碰），电机不但不往回拉，反而顺着偏离方向自己加速一直转
    Gimbal_Config.yaw_direction = 1.0f;
    Gimbal_Config.pitch_direction = -1.0f;
    Gimbal_Config.yaw_ratio = 1.0f;
    Gimbal_Config.pitch_ratio = 1.0f;

    // Gimbal_Config.angle_zero_pitch_motor = 0.17f; /* 替换为枪管水平时的实测 RS05 角度 */
    // Gimbal_Config.pitch_direction        = 1.0f;  /* 低头时电机角度增大填 +1.0f，减小填 -1.0f */

    /* Yaw 关节有效扭矩/电流系数，单位 N·m/A */
    yaw_joint_torque_per_amp = 0.6647f;
    /* Pitch 关节有效扭矩/电流系数，单位 N·m/A */
    pitch_joint_torque_per_amp = 0.6647f;

    /*
     * 示例按 1 ms 控制周期。
     * 四个 0 暂时关闭遥控器、鼠标输入；
     * 接入操作输入时，换成实际的 kx1、kx2、ky1、ky2。
     * kx1 = 0.006f -> 摇杆打满(±500)时 Yaw 速度为 ±3.0 rad/s
     * ky1 = 0.002f -> 摇杆打满(±500)时 Pitch 速度为 ±1.0 rad/s（行程只有 0.255 rad，建议先小后大）
     * kx2、ky2 为鼠标灵敏度，不用鼠标保持 0.0f
     * Yaw 左右推反了 → 把 kx1 改为 -0.006f；
     * Pitch 上下推反了 → 把 ky1 改为 -0.002f（算法内部原本对 rc_ry 带了一个负号）
     */
    Gimbal_Stabilization_Init(&Gimbal_Stabilizer, 0.006f, 0.0f, 0.0f, 0.0f, 0.001f);
    Gimbal_Stabilization_Set_Input_Deadband(&Gimbal_Stabilizer, 20.0f, 0.0f);

    /* 两轴允许的最大参考角速度，单位 rad/s，均填正数。 */
    Gimbal_Stabilization_Set_Rate_Limits(&Gimbal_Stabilizer, 15.0f, 6.0f);

    /* 相对机械零位的允许角度范围，单位 rad。1U 表示启用限位。 */
    Gimbal_Stabilization_Set_Yaw_Angle_Limit(&Gimbal_Stabilizer, 0.0f, 0.0f, 0U);

    /* 必须保证 min < max，否则函数内部会自动关闭限位 */
    Gimbal_Stabilization_Set_Pitch_Angle_Limit(&Gimbal_Stabilizer, 0.015f, 0.270f, 1U);
    yaw_world_target_synced = 0U;

    /* 保持当前初始化使用的默认模式。 */
    Gimbal_Stabilization_Set_Mode(&Gimbal_Stabilizer, Gimbal_Stabilization_Mode_BASIC);

    /* 质量为零时，一般重力补偿输出零扭矩。其余成员自动初始化为零。 */
    Gravity_Config.mass = 0.0f;

    /* 阻力幅值为零；阈值填正数，使配置满足接口要求。 */
    Yaw_Resist_Config.constant_torque = 0.3f;   /* N·m */
    Yaw_Resist_Config.cont_threshold  = 0.2f;   /* rad/s，仅用于零补偿配置 */

    Pitch_Resist_Config.constant_torque = 0.0f;
    Pitch_Resist_Config.cont_threshold  = 1.0f;

    Gimbal_Stabilization_Sync_Target(&Gimbal_Stabilizer, &Gimbal_Motor_State);
}

/**
 * @brief 更新云台反馈、自稳参考值并计算两轴控制电流
 * @param rc_input 本周期遥控器、鼠标输入
 * @param dt 本周期时长，单位 s，必须为有效正数
 * @return 1 表示完成计算，0 表示自稳更新失败
 */
uint8_t App_Gimbal_TIM_PeriodElapsedCallback(const Struct_Gimbal_RC_Input *rc_input, float dt)
{
    /* 默认清零，防止本周期失败或关闭补偿时沿用旧值 */
    Gimbal_Control.Yaw_Output_Current = 0.0f;
    Gimbal_Control.Pitch_Output_Current = 0.0f;

    Gimbal_Control.Yaw_Feedforward_Omega = 0.0f;
    Gimbal_Control.Pitch_Feedforward_Omega = 0.0f;
    Gimbal_Control.Yaw_Feedforward_Current = 0.0f;
    Gimbal_Control.Pitch_Feedforward_Current = 0.0f;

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

/**
 * @brief 双 RS05 云台自稳总控函数（含双 IMU 解耦、视线自稳、重力/阻力前馈补偿、串级 PID 与电流下发）
 *
 * @param input 本周期遥控器/鼠标输入（传入 &rc_input；无操作输入时结构体清零即可）
 * @param dt    本周期控制时间间隔，单位 s（例如 TIM6 1 kHz 时传 0.001f）
 * @return 1U 表示本周期完成自稳控制并已下发电流；0U 表示输入/配置异常，已安全下发 0 A
 *
 * @note 1. 调用前须确保 Gimbal_Config.gimbal_imu / chassis_imu / gimbal_encoder 均已指向有效结构体；
 *       2. 建议将阻塞 SPI 的 App_IMU_Data_Processing() 放在主循环前台更新 gimbal_imu，
 *          本函数在固定周期（如 1 ms）只做纯数学计算与 FDCAN 发送。
 */
uint8_t App_Gimbal_Stabilization(const Struct_Gimbal_RC_Input *input, float dt)
{
    Gimbal_Control.Yaw_Output_Current        = 0.0f;
    Gimbal_Control.Pitch_Output_Current      = 0.0f;
    Gimbal_Control.Yaw_Feedforward_Omega     = 0.0f;
    Gimbal_Control.Pitch_Feedforward_Omega   = 0.0f;
    Gimbal_Control.Yaw_Feedforward_Current   = 0.0f;
    Gimbal_Control.Pitch_Feedforward_Current = 0.0f;

    if (!gimbal_attitude_ready ||
        (Gimbal_Config.gimbal_imu == NULL) ||
        (Gimbal_Config.chassis_imu == NULL) ||
        (Gimbal_Config.gimbal_encoder == NULL) ||
        !isfinite(dt) || (dt <= 0.0f) ||
        !isfinite(Gimbal_Config.pitch_ratio) || (Gimbal_Config.pitch_ratio == 0.0f))
    {
        RobStride_RS05_Output(&hfdcan2, &Gimbal_Yaw_Motor, 0.0f);
        RobStride_RS05_Output(&hfdcan2, &Gimbal_Pitch_Motor, 0.0f);
        return 0U;
    }

    /* 1. 只算 Pitch 机械角 beta（[0.015, 0.270]），完全不用 Yaw 电机编码器 */
    float beta = Gimbal_Config.pitch_direction
               * (Gimbal_Pitch_Motor_Angle - Gimbal_Config.angle_zero_pitch_motor)
               / Gimbal_Config.pitch_ratio;
    Gimbal_Config.gimbal_encoder->Pitch = beta;
    Gimbal_Motor_State.pitch_angle      = beta;
    Gimbal_Motor_State.yaw_angle        = 0.0f;

    /* 2. 首次使能或从手动切回时，同步当前 Gimbal_Config.gimbal_imu->Yaw */
    if (yaw_world_target_synced == 0U)
    {
        yaw_world_target_angle  = Gimbal_Config.gimbal_imu->Yaw;
        yaw_world_target_synced = 1U;
        PID_Reset(&Gimbal_Control.PID_Yaw_Angle);
        PID_Reset(&Gimbal_Control.PID_Yaw_Speed);
        Gimbal_Stabilization_Sync_Target(&Gimbal_Stabilizer, &Gimbal_Motor_State);
    }

    /* 3. 操作手输入积分更新目标角 */
    // Calculate_Gimbal_Target_Omega(&Gimbal_Stabilizer, input);
    // float yaw_op_omega = Gimbal_Stabilizer.output.yaw_target_omega;
    // if (Gimbal_Stabilizer.config.yaw_omega_limit > 0.0f)
    // {
    //     if (yaw_op_omega >  Gimbal_Stabilizer.config.yaw_omega_limit) yaw_op_omega =
    //         Gimbal_Stabilizer.config.yaw_omega_limit;
    //     if (yaw_op_omega < -Gimbal_Stabilizer.config.yaw_omega_limit) yaw_op_omega =
    //         -Gimbal_Stabilizer.config.yaw_omega_limit;
    // }
    // yaw_world_target_angle += yaw_op_omega * dt;
    //
    // Gimbal_Stabilizer.config.dt = dt;
    // Gimbal_Stabilizer.output.yaw_comp_omega   = 0.0f;
    // Gimbal_Stabilizer.output.pitch_comp_omega = 0.0f;
    // Calculate_Gimbal_Final_Control_Command(&Gimbal_Stabilizer);

    /* 3.1 Yaw：操作手 ch4 输入（rc_input.rc_rx）积分更新大地系目标角 */
    Calculate_Gimbal_Target_Omega(&Gimbal_Stabilizer, input);
    float yaw_op_omega = Gimbal_Stabilizer.output.yaw_target_omega;
    if (Gimbal_Stabilizer.config.yaw_omega_limit > 0.0f)
    {
        if (yaw_op_omega >  Gimbal_Stabilizer.config.yaw_omega_limit) yaw_op_omega =
            Gimbal_Stabilizer.config.yaw_omega_limit;
        if (yaw_op_omega < -Gimbal_Stabilizer.config.yaw_omega_limit) yaw_op_omega =
            -Gimbal_Stabilizer.config.yaw_omega_limit;
    }
    yaw_world_target_angle += yaw_op_omega * dt;

    /* 3.2 Pitch：左手油门杆 ch3（1000~2000）直接线性映射到软限位 [pitch_min, pitch_max] */
    float pitch_min = GIMBAL_MANUAL_PITCH_MIN_RAD;
    float pitch_max = GIMBAL_MANUAL_PITCH_MAX_RAD;
    if ((Gimbal_Stabilizer.config.pitch_angle_limit_enable != 0U) &&
        (Gimbal_Stabilizer.config.pitch_angle_min < Gimbal_Stabilizer.config.pitch_angle_max))
    {
        pitch_min = Gimbal_Stabilizer.config.pitch_angle_min;
        pitch_max = Gimbal_Stabilizer.config.pitch_angle_max;
    }

    float pitch_cmd_angle = Gimbal_Stabilizer.output.pitch_target_angle; /* 非法脉宽时保持原目标角 */
    if (!CRSF_IsFailsafe() && (ch3 >= RC_CH_VALID_MIN_US) && (ch3 <= RC_CH_VALID_MAX_US))
    {
        uint16_t ch3_clamped = ch3;
        if (ch3_clamped < RC_CH_MIN_US)
        {
            ch3_clamped = RC_CH_MIN_US;
        }
        else if (ch3_clamped > RC_CH_MAX_US)
        {
            ch3_clamped = RC_CH_MAX_US;
        }

        float pitch_ratio_01 = (float)(ch3_clamped - RC_CH_MIN_US)
                             / (float)(RC_CH_MAX_US - RC_CH_MIN_US);
        /* 若油门杆上下推方向与抬头/低头相反，取消下面这行注释： */
        // pitch_ratio_01 = 1.0f - pitch_ratio_01;

        pitch_cmd_angle = pitch_min + pitch_ratio_01 * (pitch_max - pitch_min);
    }

    /* 平滑限速：防止刚切入自稳时油门杆与当前枪管角度差距过大导致猛甩，同时算出前馈角速度 */
    float pitch_prev_target = Gimbal_Stabilizer.output.pitch_target_angle;
    float pitch_delta       = pitch_cmd_angle - pitch_prev_target;
    float max_pitch_step    = 2.0f * dt; /* 最大跟随角速度 2.0 rad/s，可按手感调大/调小 */
    if (pitch_delta >  max_pitch_step) pitch_delta =  max_pitch_step;
    if (pitch_delta < -max_pitch_step) pitch_delta = -max_pitch_step;

    Gimbal_Stabilizer.output.pitch_target_angle = pitch_prev_target + pitch_delta;
    Gimbal_Stabilizer.output.pitch_ff_omega     = pitch_delta / dt;

    /* 4. 直接使用 Gimbal_Config.gimbal_imu->Gyro_X/Y/Z 作为速度环对地角速度反馈 */
    Gimbal_Control.Yaw_Now_Omega   = -Gimbal_Config.gimbal_imu->Gyro_X * sinf(beta)
                                   +  Gimbal_Config.gimbal_imu->Gyro_Z * cosf(beta);
    Gimbal_Control.Pitch_Now_Omega =  Gimbal_Config.gimbal_imu->Gyro_Y;

    Gimbal_Control.Yaw_Feedforward_Omega   = yaw_op_omega;
    Gimbal_Control.Pitch_Feedforward_Omega = Gimbal_Stabilizer.output.pitch_ff_omega;

    /* 5. 阻力前馈补偿 */
    float yaw_resist_torque = Calculate_Gimbal_Axis_Resist_Low(
        yaw_op_omega - Gimbal_Config.chassis_imu->Gyro_Z, &Yaw_Resist_Config);
    float pitch_resist_torque = Calculate_Gimbal_Axis_Resist_Low(
        Gimbal_Stabilizer.output.pitch_ff_omega, &Pitch_Resist_Config);

    if (isfinite(yaw_joint_torque_per_amp) && (yaw_joint_torque_per_amp > 0.0f))
        Gimbal_Control.Yaw_Feedforward_Current = yaw_resist_torque / yaw_joint_torque_per_amp;
    if (isfinite(pitch_joint_torque_per_amp) && (pitch_joint_torque_per_amp > 0.0f))
        Gimbal_Control.Pitch_Feedforward_Current = pitch_resist_torque / pitch_joint_torque_per_amp;

    /* 6. 串级闭环：Yaw 角度反馈直接传 Gimbal_Config.gimbal_imu->Yaw */
    Gimbal_Control.PID_Yaw_Angle.D_T   = dt;
    Gimbal_Control.PID_Yaw_Speed.D_T   = dt;
    Gimbal_Control.PID_Pitch_Angle.D_T = dt;
    Gimbal_Control.PID_Pitch_Speed.D_T = dt;

    Gimbal_Control_Loop(&Gimbal_Control,
                        yaw_world_target_angle,
                        Gimbal_Stabilizer.output.pitch_target_angle,
                        Gimbal_Config.gimbal_imu->Yaw,
                        Gimbal_Motor_State.pitch_angle);

    /* 7. 限幅下发给两台 RS05 */
    float yaw_cmd_current = Gimbal_Clamp_Current(
        Gimbal_Config.yaw_direction * Gimbal_Control.Yaw_Output_Current,
        GIMBAL_YAW_MAX_CURRENT_A);
    float pitch_cmd_current = Gimbal_Clamp_Current(
        Gimbal_Config.pitch_direction * Gimbal_Control.Pitch_Output_Current,
        GIMBAL_PITCH_MAX_CURRENT_A);

    RobStride_RS05_Output(&hfdcan2, &Gimbal_Yaw_Motor, yaw_cmd_current);
    RobStride_RS05_Output(&hfdcan2, &Gimbal_Pitch_Motor, pitch_cmd_current);

    return 1U;
}

/**
 * @brief 云台手动控制函数
 * @details
 *   - ch3（1000~2000）线性映射到 Pitch 两个限位角度 [pitch_min, pitch_max]
 *   - ch4（1000~2000，中位 1500）控制 Yaw 手动角速度（带中位死区）
 *   - 遥控失控或通道值非法时：Yaw 目标速度清零，Pitch 保持当前角度，防止撞限位
 */
void App_Gimbal_Manual(void)
{
    yaw_world_target_synced = 0U;

    /* 切回自稳模式时强制重新同步当前机械角，避免猛甩 */
    Gimbal_Stabilization_Invalidate_Target(&Gimbal_Stabilizer);

    /* 确保两台 RS05 处于手动所需的控制方式 */
    RobStride_RS05_Set_Control_Method(&Gimbal_Yaw_Motor, Control_Method_OMEGA);
    RobStride_RS05_Set_Control_Method(&Gimbal_Pitch_Motor, Control_Method_ANGLE);

    /* 1. 失控或通道未收到有效 uint16_t 脉宽时安全保持 */
    if (CRSF_IsFailsafe() ||
        (ch3 < RC_CH_VALID_MIN_US) || (ch3 > RC_CH_VALID_MAX_US) ||
        (ch4 < RC_CH_VALID_MIN_US) || (ch4 > RC_CH_VALID_MAX_US))
    {
        RobStride_RS05_Set_Target_Omega(&Gimbal_Yaw_Motor, 0.0f);
        RobStride_RS05_Set_Target_Angle(&Gimbal_Pitch_Motor,
                                        RobStride_RS05_Get_Now_Angle(&Gimbal_Pitch_Motor));
        return;
    }

    /* 2. 读取 Pitch 两个限位角度（优先复用自稳限位配置） */
    float pitch_min = GIMBAL_MANUAL_PITCH_MIN_RAD;
    float pitch_max = GIMBAL_MANUAL_PITCH_MAX_RAD;
    if ((Gimbal_Stabilizer.config.pitch_angle_limit_enable != 0U) &&
        (Gimbal_Stabilizer.config.pitch_angle_min < Gimbal_Stabilizer.config.pitch_angle_max))
    {
        pitch_min = Gimbal_Stabilizer.config.pitch_angle_min;
        pitch_max = Gimbal_Stabilizer.config.pitch_angle_max;
    }

    /* 3. ch3（uint16_t: 1000~2000）钳位并映射到 [pitch_min, pitch_max] */
    uint16_t ch3_clamped = ch3;
    if (ch3_clamped < RC_CH_MIN_US)
    {
        ch3_clamped = RC_CH_MIN_US;
    }
    else if (ch3_clamped > RC_CH_MAX_US)
    {
        ch3_clamped = RC_CH_MAX_US;
    }

    float pitch_ratio_01 = (float)(ch3_clamped - RC_CH_MIN_US)
                         / (float)(RC_CH_MAX_US - RC_CH_MIN_US);
    /* 如果拨杆上下与抬头低头方向相反，改为：pitch_ratio_01 = 1.0f - pitch_ratio_01; */
    float pitch_target_angle = pitch_min + pitch_ratio_01 * (pitch_max - pitch_min);

    /* 4. ch4（uint16_t: 1000~2000，中位 1500）整型去死区后映射为 Yaw 手动角速度 */
    uint16_t ch4_clamped = ch4;
    if (ch4_clamped < RC_CH_MIN_US)
    {
        ch4_clamped = RC_CH_MIN_US;
    }
    else if (ch4_clamped > RC_CH_MAX_US)
    {
        ch4_clamped = RC_CH_MAX_US;
    }

    int32_t yaw_delta = (int32_t)ch4_clamped - (int32_t)RC_CH_MID_US;
    float yaw_target_omega = 0.0f;
    if (yaw_delta > GIMBAL_MANUAL_YAW_DEADBAND_US)
    {
        yaw_target_omega = (float)(yaw_delta - GIMBAL_MANUAL_YAW_DEADBAND_US)
                         / (float)((int32_t)(RC_CH_MAX_US - RC_CH_MID_US) - GIMBAL_MANUAL_YAW_DEADBAND_US)
                         * GIMBAL_MANUAL_YAW_MAX_OMEGA;
    }
    else if (yaw_delta < -GIMBAL_MANUAL_YAW_DEADBAND_US)
    {
        yaw_target_omega = (float)(yaw_delta + GIMBAL_MANUAL_YAW_DEADBAND_US)
                         / (float)((int32_t)(RC_CH_MID_US - RC_CH_MIN_US) - GIMBAL_MANUAL_YAW_DEADBAND_US)
                         * GIMBAL_MANUAL_YAW_MAX_OMEGA;
    }
    /* 若左右转向相反，加一句：yaw_target_omega = -yaw_target_omega; */

    /* 5. 下发目标值给 RS05 PID */
    RobStride_RS05_Set_Target_Angle(&Gimbal_Pitch_Motor, pitch_target_angle);
    RobStride_RS05_Set_Target_Omega(&Gimbal_Yaw_Motor, yaw_target_omega);
}
