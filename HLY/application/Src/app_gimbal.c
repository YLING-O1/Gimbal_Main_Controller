/**
 * @file app_gimbal.c
 * @brief 云台机械角换算、自稳计算和手动控制实现。
 * @author YLING
 * @date 2026/12/20
 *
 * 根据编码器与 IMU 反馈生成双轴控制目标，执行串级 PID 和前馈补偿。
 * 控制周期以 s 为单位，退出自稳时撤销目标同步，恢复时按当前姿态重新建立目标。
 */

#include "app_gimbal.h"
#include "alg_gimbal_with_IMU.h"
#include "alg_gimbal_stabilization.h"
#include "alg_PID.h"
#include "alg_rotation_matrix.h"
#include "app_data_exchange.h"
#include "app_IMU.h"
#include "app_motor.h"
#include "app_remote_control.h"
#include "dvc_CRSF.h"

#define GIMBAL_PI     3.14159265f
#define GIMBAL_TWO_PI 6.28318531f

static Struct_IMU_Data gimbal_imu_instance = {0};
static Struct_Gimbal_Encoder_Data gimbal_encoder_instance = {0};
static float yaw_world_target_angle  = 0.0f;
static float pitch_world_target_angle = 0.0f;
static volatile uint8_t yaw_world_target_synced = 0U;

/* SA 拨到使能档后的双轴归位状态（仅由 TIM6 推进） */
static volatile uint8_t gimbal_homing_active = 0U;
static uint8_t  gimbal_homing_synced         = 0U;
static float    gimbal_home_yaw_prev_rel     = 0.0f;
static float    gimbal_home_yaw_cont         = 0.0f;
static float    gimbal_home_yaw_target       = 0.0f;
static float    gimbal_home_pitch_target     = 0.0f;
static uint32_t gimbal_home_elapsed_ms       = 0U;
static uint32_t gimbal_home_settle_ms        = 0U;

static float Gimbal_Wrap_PI(float angle)
{
    if (!isfinite(angle))
    {
        return 0.0f;
    }
    angle = fmodf(angle, GIMBAL_TWO_PI);
    if (angle > GIMBAL_PI)
    {
        angle -= GIMBAL_TWO_PI;
    }
    else if (angle < -GIMBAL_PI)
    {
        angle += GIMBAL_TWO_PI;
    }
    return angle;
}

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

/**
 * @brief 将两轴电机角度换算为云台机械角。
 *
 * 扣除零位后按方向系数与传动比换算，结果以 rad 同时写入编码器对象和电机状态。
 * 调用前须绑定编码器对象并配置非零传动比。
 */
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

/**
 * @brief 初始化云台反馈、控制环与自稳参数。
 *
 * 绑定两路 IMU 和编码器，注册底盘接收回调并初始化温控、双轴 PID、方向系数与机械限位。
 */
void App_Gimbal_Init(void)
{
    /* 先绑定三个指针，后面 App_IMU_Data_Processing 才能安全写 Gimbal_Config.gimbal_imu->... */
    Gimbal_Config.gimbal_imu     = &gimbal_imu_instance;
    Gimbal_Config.chassis_imu    = &chassis_imu; /* 来自 app_data_exchange.h */
    Gimbal_Config.gimbal_encoder = &gimbal_encoder_instance;

    App_IMU_Init(80.0f, 20.0f, 0.0f, 40.0f);

    Gimbal_Controller_Init(&Gimbal_Control);

    /* ================= 自稳专用串级 PID（与手动模式电机 PID 独立） ================= */

    /* Yaw 外环（角度环）：输入 rad -> 输出目标角速度 rad/s */
    PID_Init(&Gimbal_Control.PID_Yaw_Angle,
             10.0f, 0.0f, 0.08f, 0.0f,                       /* K_P, K_I, K_D, K_F */
             0.5f, 12.0f,                                    /* I_Out_Max, Out_Max (rad/s) */
             0.001f, 0.0f,                                   /* D_T (s), Dead_Zone (rad) */
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,
             PID_D_First_Enable);
    PID_Set_D_Filter_Tau(&Gimbal_Control.PID_Yaw_Angle, 0.008f);

    /* Yaw 内环（速度环）：输入 rad/s -> 输出电流 A */
    PID_Init(&Gimbal_Control.PID_Yaw_Speed,
             1.0f, 2.0f, 0.0f, 0.0f,                         /* K_P, K_I, K_D, K_F */
             1.5f, 8.0f,                                     /* I_Out_Max (A), Out_Max (A) */
             0.001f, 0.0f,                                   /* D_T (s), Dead_Zone (rad/s) */
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 2.5f,
             PID_D_First_Enable);

    /* Pitch 外环（角度环）：输入 rad -> 输出目标角速度 rad/s */
    PID_Init(&Gimbal_Control.PID_Pitch_Angle,
             8.0f, 0.0f, 0.05f, 0.0f,                        /* K_P, K_I, K_D, K_F */
             0.3f, 6.0f,                                     /* I_Out_Max, Out_Max (rad/s) */
             0.001f, 0.0f,                                   /* D_T (s), Dead_Zone (rad) */
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,
             PID_D_First_Enable);
    PID_Set_D_Filter_Tau(&Gimbal_Control.PID_Pitch_Angle, 0.008f);

    /* Pitch 内环（速度环）：输入 rad/s -> 输出电流 A */
    PID_Init(&Gimbal_Control.PID_Pitch_Speed,
             1.4f, 3.5f, 0.0f, 0.0f,                         /* K_P, K_I, K_D, K_F */
             2.5f, 6.0f,                                     /* I_Out_Max (A), Out_Max (A) */
             0.001f, 0.0f,                                   /* D_T (s), Dead_Zone (rad/s) */
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 2.0f,
             PID_D_First_Enable);

    //方向对了（负反馈）：手能明显感觉到电机在往右回顶，松手后云台会自己拉回原位。
    //方向反了（正反馈）：一碰云台（甚至刚上电没碰），电机不但不往回拉，反而顺着偏离方向自己加速一直转
    Gimbal_Config.yaw_direction          = -1.0f;
    Gimbal_Config.pitch_direction        = -1.0f;
    Gimbal_Config.yaw_ratio              = 1.0f;
    Gimbal_Config.pitch_ratio            = 1.0f;
    Gimbal_Config.angle_zero_yaw_motor   = 1.498105f; /* 上电手动把云台对准底盘正前方，填入实测的 Gimbal_Yaw_Motor_Angle */
    Gimbal_Config.angle_zero_pitch_motor = 0.03f;     /* 枪管水平时的实测 RS05 角度 */

    /* Yaw 关节有效扭矩/电流系数，单位 N·m/A */
    yaw_joint_torque_per_amp = 0.6647f;
    /* Pitch 关节有效扭矩/电流系数，单位 N·m/A */
    pitch_joint_torque_per_amp = 0.6647f;

    /*
     * 示例按 1 ms 控制周期。
     * 四个 0 暂时关闭遥控器、鼠标输入；
     * 接入操作输入时，换成实际的 kx1、kx2、ky1、ky2。
     * kx1 = 0.006f -> 摇杆打满(±500)时 Yaw 速度为 ±3.0 rad/s
     * ky1 = 0.002f -> 摇杆打满(±500)时 Pitch 速度为 ±1.0 rad/s（软限位行程 0.3 rad，建议先小后大）
     * kx2、ky2 为鼠标灵敏度，不用鼠标保持 0.0f
     * Yaw 左右推反了 → 把 kx1 改为 -0.006f；
     * Pitch 上下推反了 → 把 ky1 改为 -0.002f（算法内部原本对 rc_ry 带了一个负号）
     */
    /* 启用 CH4 的 Yaw 灵敏度；仅在 app_remote_control.c 中小陀螺模式（CHASSIS_SPIN）下才写入非零 rc_rx */
    Gimbal_Stabilization_Init(&Gimbal_Stabilizer, -0.006f, 0.0f, 0.0f, 0.0f, 0.001f);
    Gimbal_Stabilization_Set_Input_Deadband(&Gimbal_Stabilizer, 20.0f, 0.0f);

    /* 两轴允许的最大参考角速度，单位 rad/s，均填正数。 */
    Gimbal_Stabilization_Set_Rate_Limits(&Gimbal_Stabilizer, 15.0f, 6.0f);

    /* 相对机械零位的允许角度范围，单位 rad。1U 表示启用限位。 */
    Gimbal_Stabilization_Set_Yaw_Angle_Limit(&Gimbal_Stabilizer, 0.0f, 0.0f, 0U);

    /* 由 RS05 原始电机软限位自动换算为 Pitch 机械角 beta 限位，并保证 min < max */
    float pitch_beta_a = Gimbal_Config.pitch_direction
                       * (GIMBAL_MANUAL_PITCH_MIN_RAD - Gimbal_Config.angle_zero_pitch_motor)
                       / Gimbal_Config.pitch_ratio;
    float pitch_beta_b = Gimbal_Config.pitch_direction
                       * (GIMBAL_MANUAL_PITCH_MAX_RAD - Gimbal_Config.angle_zero_pitch_motor)
                       / Gimbal_Config.pitch_ratio;
    float pitch_beta_min = (pitch_beta_a < pitch_beta_b) ? pitch_beta_a : pitch_beta_b;
    float pitch_beta_max = (pitch_beta_a < pitch_beta_b) ? pitch_beta_b : pitch_beta_a;
    Gimbal_Stabilization_Set_Pitch_Angle_Limit(&Gimbal_Stabilizer, pitch_beta_min, pitch_beta_max, 1U);

    yaw_world_target_synced = 0U;
    App_Gimbal_Cancel_Homing();

    /* 保持当前初始化使用的默认模式。 */
    Gimbal_Stabilization_Set_Mode(&Gimbal_Stabilizer, Gimbal_Stabilization_Mode_BASIC);

    /* 质量为零时，一般重力补偿输出零扭矩。其余成员自动初始化为零。 */
    Gravity_Config.mass = 0.0f;

    /* 先清零阻力前馈，待纯串级 PID 调顺且核对底盘/云台 Gyro_Z 同号后再按实测静摩擦补回（如 0.05f~0.15f N·m） */
    Yaw_Resist_Config.constant_torque = 0.0f;   /* N·m */
    Yaw_Resist_Config.cont_threshold  = 0.2f;   /* rad/s */

    Pitch_Resist_Config.constant_torque = 0.0f;
    Pitch_Resist_Config.cont_threshold  = 1.0f;

    Gimbal_Stabilization_Sync_Target(&Gimbal_Stabilizer, &Gimbal_Motor_State);
}

/**
 * @brief 更新云台机械角参考并计算两轴控制电流
 *
 * 结合双 IMU 反馈、重力及阻力前馈执行串级 PID，结果保存在 Gimbal_Control 中，由调用方发送。
 *
 * @param rc_input 本周期遥控器、鼠标输入
 * @param dt 本周期时长，单位 s，必须为有效正数
 * @return 1 表示完成计算，0 表示自稳更新失败
 */
uint8_t App_Gimbal_TIM_PeriodElapsedCallback(const Struct_Gimbal_RC_Input *rc_input, float dt)
{
    Struct_IMU_Data chassis_imu_snap = {0};
    Struct_Chassis_To_Gimbal_Status chassis_status_snap = {0};
    const bool chassis_ok = App_Data_Exchange_Get_Chassis_Snapshot(&chassis_imu_snap,
                                                                   &chassis_status_snap);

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
    Calculate_Gimbal_Motor_Omega(&chassis_imu_snap, Gimbal_Config.gimbal_imu, Gimbal_Config.gimbal_encoder,
                                 &Gimbal_Control.Yaw_Now_Omega, &Gimbal_Control.Pitch_Now_Omega);

    /* 3. 生成本周期的目标机械角、速度前馈。 */
    if (!Gimbal_Stabilization_Update(&Gimbal_Stabilizer, rc_input, &chassis_imu_snap, &Gimbal_Motor_State, dt))
    {
        return 0U;
    }

    /* 4. 将自稳输出的最终参考速度写入速度前馈。 */
    Gimbal_Control.Yaw_Feedforward_Omega = Gimbal_Stabilizer.output.yaw_ff_omega;

    Gimbal_Control.Pitch_Feedforward_Omega = Gimbal_Stabilizer.output.pitch_ff_omega;

    /* 5.1 力补偿,暂未接入时，电流前馈保持函数开头设置的 0。*/
    /* 重力补偿，输出单位 N*m。 */
    if (chassis_ok && chassis_status_snap.solved_valid)
    {
        Calculate_Gimbal_General_Gravity_Comp(&chassis_imu_snap, Gimbal_Config.gimbal_encoder,
                                              &Gravity_Config, &gravity_torque);
    }
    else
    {
        gravity_torque.yaw_torque   = 0.0f;
        gravity_torque.pitch_torque = 0.0f;
    }

    /* 5.2 阻力补偿，使用自稳模块生成的最终参考角速度。 */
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
 * @brief 以云台 IMU 姿态为参考执行自稳并发送两轴电流。
 *
 * 首次同步时锁定当前姿态，随后积分更新 Yaw 目标并保持 Pitch 目标。
 * 叠加阻力前馈后对电流限幅，并禁止 Pitch 在限位处继续向外驱动。姿态未就绪或配置检查失败时请求零电流。
 *
 * @param input 本周期遥控器/鼠标输入（传入 &rc_input；无操作输入时结构体清零即可）
 * @param dt    本周期控制时间间隔，单位 s（例如 TIM6 1 kHz 时传 0.001f）
 * @return 完成控制计算并调用电流发送接口时返回 1，检查未通过时请求零电流并返回 0。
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
        if ((Gimbal_Pitch_Motor.Motor_Status == Motor_Status_Enable) && (Gimbal_Pitch_Motor.mode_state == 2U))
        {
            RobStride_RS05_Output(&hfdcan2, &Gimbal_Pitch_Motor, 0.0f);
        }
        return 0U;
    }

    /* 1. 只算 Pitch 机械角 beta（[-0.015, 0.348]），完全不用 Yaw 电机编码器 */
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
        pitch_world_target_angle = Gimbal_Config.gimbal_imu->Pitch; /* 若要强制锁水平可写 0.0f */
        yaw_world_target_synced = 1U;
        PID_Reset(&Gimbal_Control.PID_Yaw_Angle);
        PID_Reset(&Gimbal_Control.PID_Yaw_Speed);
        PID_Reset(&Gimbal_Control.PID_Pitch_Angle);
        PID_Reset(&Gimbal_Control.PID_Pitch_Speed);
        Gimbal_Stabilization_Sync_Target(&Gimbal_Stabilizer, &Gimbal_Motor_State);
    }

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

    /* 3.2 Pitch：忽略 ch3，大地系目标角保持不变 */
    Gimbal_Stabilizer.output.pitch_ff_omega = 0.0f;

    /* 4. 直接使用 Gimbal_Config.gimbal_imu->Gyro_X/Y/Z 作为速度环对地角速度反馈 */
    Gimbal_Control.Yaw_Now_Omega   = -Gimbal_Config.gimbal_imu->Gyro_X * sinf(beta)
                                   +  Gimbal_Config.gimbal_imu->Gyro_Z * cosf(beta);
    Gimbal_Control.Pitch_Now_Omega =  Gimbal_Config.gimbal_imu->Gyro_Y;

    Gimbal_Control.Yaw_Feedforward_Omega   = yaw_op_omega;
    Gimbal_Control.Pitch_Feedforward_Omega = Gimbal_Stabilizer.output.pitch_ff_omega;

    /* 5. 阻力前馈补偿 */
    Struct_IMU_Data chassis_imu_snap = {0};
    Struct_Chassis_To_Gimbal_Status chassis_st_snap = {0};
    float chassis_gyro_z = 0.0f;
    if (App_Data_Exchange_Get_Chassis_Snapshot(&chassis_imu_snap, &chassis_st_snap) &&
        chassis_st_snap.imu_valid && isfinite(chassis_imu_snap.Gyro_Z))
    {
        chassis_gyro_z = chassis_imu_snap.Gyro_Z;
    }
    float yaw_resist_torque = Calculate_Gimbal_Axis_Resist_Low(
        yaw_op_omega - chassis_gyro_z, &Yaw_Resist_Config);
    float pitch_resist_torque = Calculate_Gimbal_Axis_Resist_Low(
        Gimbal_Stabilizer.output.pitch_ff_omega, &Pitch_Resist_Config);

    if (isfinite(yaw_joint_torque_per_amp) && (yaw_joint_torque_per_amp > 0.0f))
        Gimbal_Control.Yaw_Feedforward_Current = yaw_resist_torque / yaw_joint_torque_per_amp;
    if (isfinite(pitch_joint_torque_per_amp) && (pitch_joint_torque_per_amp > 0.0f))
        Gimbal_Control.Pitch_Feedforward_Current = pitch_resist_torque / pitch_joint_torque_per_amp;

    /* 6. 串级闭环：Yaw 和 Pitch 角度反馈均使用云台 IMU 大地系欧拉角 */
    Gimbal_Control.PID_Yaw_Angle.D_T   = dt;
    Gimbal_Control.PID_Yaw_Speed.D_T   = dt;
    Gimbal_Control.PID_Pitch_Angle.D_T = dt;
    Gimbal_Control.PID_Pitch_Speed.D_T = dt;

    Gimbal_Control_Loop(&Gimbal_Control,
                    yaw_world_target_angle,
                    pitch_world_target_angle,
                    Gimbal_Config.gimbal_imu->Yaw,
                    Gimbal_Config.gimbal_imu->Pitch);

    /* 7. 限幅下发给两台 RS05 */
    float yaw_cmd_current = Gimbal_Clamp_Current(
        Gimbal_Config.yaw_direction * Gimbal_Control.Yaw_Output_Current,
        GIMBAL_YAW_MAX_CURRENT_A);
    float pitch_cmd_current = Gimbal_Clamp_Current(
        Gimbal_Config.pitch_direction * Gimbal_Control.Pitch_Output_Current,
        GIMBAL_PITCH_MAX_CURRENT_A);

    /* 机械软限位保护：快撞到物理上下限时，禁止继续往限位外输出电流 */
    if ((Gimbal_Pitch_Motor_Angle <= GIMBAL_MANUAL_PITCH_MIN_RAD) && (pitch_cmd_current < 0.0f))
    {
        pitch_cmd_current = 0.0f;
    }
    else if ((Gimbal_Pitch_Motor_Angle >= GIMBAL_MANUAL_PITCH_MAX_RAD) && (pitch_cmd_current > 0.0f))
    {
        pitch_cmd_current = 0.0f;
    }

    RobStride_RS05_Output(&hfdcan2, &Gimbal_Yaw_Motor, yaw_cmd_current);
    if ((Gimbal_Pitch_Motor.Motor_Status == Motor_Status_Enable) && (Gimbal_Pitch_Motor.mode_state == 2U))
    {
        RobStride_RS05_Output(&hfdcan2, &Gimbal_Pitch_Motor, pitch_cmd_current);
    }

    return 1U;
}

/**
 * @brief 根据遥控通道设置手动云台目标。
 *
 * CH3 映射为 Pitch 目标角，CH4 扣除中位死区后映射为 Yaw 角速度。
 * 失控或通道越界时将 Yaw 目标速度清零，并以当前 Pitch 角作为保持目标。
 */
void App_Gimbal_Manual(void)
{
    /* 切回自稳模式时强制重新同步当前姿态角与机械角，避免猛甩 */
    App_Gimbal_Reset_Stabilization_Target();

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
    // if ((Gimbal_Stabilizer.config.pitch_angle_limit_enable != 0U) &&
    //     (Gimbal_Stabilizer.config.pitch_angle_min < Gimbal_Stabilizer.config.pitch_angle_max))
    // {
    //     pitch_min = Gimbal_Stabilizer.config.pitch_angle_min;
    //     pitch_max = Gimbal_Stabilizer.config.pitch_angle_max;
    // }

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

/**
 * @brief 撤销云台自稳目标同步。
 *
 * 清除世界坐标系目标同步标志并使自稳器目标失效，下次进入自稳时按当前姿态重新同步。
 */
void App_Gimbal_Reset_Stabilization_Target(void)
{
    yaw_world_target_synced = 0U;
    Gimbal_Stabilization_Invalidate_Target(&Gimbal_Stabilizer);
}

void App_Gimbal_Start_Homing(void)
{
    gimbal_homing_active     = 1U;
    gimbal_homing_synced     = 0U;
    gimbal_home_yaw_prev_rel = 0.0f;
    gimbal_home_yaw_cont     = 0.0f;
    gimbal_home_yaw_target   = 0.0f;
    gimbal_home_pitch_target = 0.0f;
    gimbal_home_elapsed_ms   = 0U;
    gimbal_home_settle_ms    = 0U;
    yaw_world_target_synced  = 0U;
}

void App_Gimbal_Cancel_Homing(void)
{
    gimbal_homing_active     = 0U;
    gimbal_homing_synced     = 0U;
    gimbal_home_elapsed_ms   = 0U;
    gimbal_home_settle_ms    = 0U;
}

uint8_t App_Gimbal_Is_Homing(void)
{
    return gimbal_homing_active;
}

uint8_t App_Gimbal_Homing(float dt)
{
    if (gimbal_homing_active == 0U)
    {
        return 0U;
    }

    if ((Gimbal_Config.gimbal_imu == NULL) ||
        (Gimbal_Config.gimbal_encoder == NULL) ||
        !isfinite(dt) || (dt <= 0.0f) ||
        !isfinite(Gimbal_Config.yaw_ratio) || (fabsf(Gimbal_Config.yaw_ratio) <= 1e-6f) ||
        !isfinite(Gimbal_Config.pitch_ratio) || (fabsf(Gimbal_Config.pitch_ratio) <= 1e-6f))
    {
        App_Gimbal_Cancel_Homing();
        RobStride_RS05_Output(&hfdcan2, &Gimbal_Yaw_Motor, 0.0f);
        RobStride_RS05_Output(&hfdcan2, &Gimbal_Pitch_Motor, 0.0f);
        return 0U;
    }

    /* 等待云台姿态解算就绪，确保 Pitch 水平基准有效 */
    if (!gimbal_attitude_ready)
    {
        RobStride_RS05_Output(&hfdcan2, &Gimbal_Yaw_Motor, 0.0f);
        RobStride_RS05_Output(&hfdcan2, &Gimbal_Pitch_Motor, 0.0f);
        return 1U;
    }

    /* 1. 计算 Yaw 相对底盘正前方的机械角（折算到 [-pi, pi]）以及 Pitch 机械角 */
    float yaw_rel_now = Gimbal_Wrap_PI(Gimbal_Config.yaw_direction
                                     * (Gimbal_Yaw_Motor_Angle - Gimbal_Config.angle_zero_yaw_motor)
                                     / Gimbal_Config.yaw_ratio);
    float beta = Gimbal_Config.pitch_direction
               * (Gimbal_Pitch_Motor_Angle - Gimbal_Config.angle_zero_pitch_motor)
               / Gimbal_Config.pitch_ratio;
    Gimbal_Config.gimbal_encoder->Yaw   = yaw_rel_now;
    Gimbal_Config.gimbal_encoder->Pitch = beta;
    Gimbal_Motor_State.yaw_angle        = yaw_rel_now;
    Gimbal_Motor_State.pitch_angle      = beta;

    float pitch_world_now = Gimbal_Config.gimbal_imu->Pitch;

    /* 2. 首拍以当前姿态为斜坡起点，避免大角度突变甩头 */
    if (gimbal_homing_synced == 0U)
    {
        gimbal_home_yaw_prev_rel = yaw_rel_now;
        gimbal_home_yaw_cont     = yaw_rel_now;
        gimbal_home_yaw_target   = yaw_rel_now;
        gimbal_home_pitch_target = pitch_world_now;
        gimbal_home_elapsed_ms   = 0U;
        gimbal_home_settle_ms    = 0U;
        gimbal_homing_synced     = 1U;

        PID_Reset(&Gimbal_Control.PID_Yaw_Angle);
        PID_Reset(&Gimbal_Control.PID_Yaw_Speed);
        PID_Reset(&Gimbal_Control.PID_Pitch_Angle);
        PID_Reset(&Gimbal_Control.PID_Pitch_Speed);
    }
    else
    {
        /* 连续解缠相对角，防止起点接近 ±pi 时跨界跳变 */
        gimbal_home_yaw_cont += Gimbal_Wrap_PI(yaw_rel_now - gimbal_home_yaw_prev_rel);
        gimbal_home_yaw_prev_rel = yaw_rel_now;
    }

    /* 3. 生成向 0 收敛的平滑斜坡目标与速度前馈 */
    float yaw_step = GIMBAL_HOME_YAW_SPEED_RAD_S * dt;
    float yaw_ff_omega = 0.0f;
    if (gimbal_home_yaw_target > yaw_step)
    {
        gimbal_home_yaw_target -= yaw_step;
        yaw_ff_omega = -GIMBAL_HOME_YAW_SPEED_RAD_S;
    }
    else if (gimbal_home_yaw_target < -yaw_step)
    {
        gimbal_home_yaw_target += yaw_step;
        yaw_ff_omega = GIMBAL_HOME_YAW_SPEED_RAD_S;
    }
    else
    {
        yaw_ff_omega = -gimbal_home_yaw_target / dt;
        gimbal_home_yaw_target = 0.0f;
    }

    float pitch_step = GIMBAL_HOME_PITCH_SPEED_RAD_S * dt;
    float pitch_ff_omega = 0.0f;
    if (gimbal_home_pitch_target > pitch_step)
    {
        gimbal_home_pitch_target -= pitch_step;
        pitch_ff_omega = -GIMBAL_HOME_PITCH_SPEED_RAD_S;
    }
    else if (gimbal_home_pitch_target < -pitch_step)
    {
        gimbal_home_pitch_target += pitch_step;
        pitch_ff_omega = GIMBAL_HOME_PITCH_SPEED_RAD_S;
    }
    else
    {
        pitch_ff_omega = -gimbal_home_pitch_target / dt;
        gimbal_home_pitch_target = 0.0f;
    }

    /* 4. 串级闭环控制：Yaw 以相对编码器角和电机角速度归零，Pitch 以 IMU 俯仰角归零（水平） */
    Gimbal_Control.Yaw_Now_Omega             = Gimbal_Config.yaw_direction * Gimbal_Yaw_Motor_Omega
                                             / Gimbal_Config.yaw_ratio;
    Gimbal_Control.Pitch_Now_Omega           = Gimbal_Config.gimbal_imu->Gyro_Y;
    Gimbal_Control.Yaw_Feedforward_Omega     = yaw_ff_omega;
    Gimbal_Control.Pitch_Feedforward_Omega   = pitch_ff_omega;
    Gimbal_Control.Yaw_Feedforward_Current   = 0.0f;
    Gimbal_Control.Pitch_Feedforward_Current = 0.0f;

    Gimbal_Control.PID_Yaw_Angle.D_T   = dt;
    Gimbal_Control.PID_Yaw_Speed.D_T   = dt;
    Gimbal_Control.PID_Pitch_Angle.D_T = dt;
    Gimbal_Control.PID_Pitch_Speed.D_T = dt;

    Gimbal_Control_Loop(&Gimbal_Control,
                        gimbal_home_yaw_target,
                        gimbal_home_pitch_target,
                        gimbal_home_yaw_cont,
                        pitch_world_now);

    /* 5. 限幅与 Pitch 软限位保护后下发两台 RS05 */
    float yaw_cmd_current = Gimbal_Clamp_Current(
        Gimbal_Config.yaw_direction * Gimbal_Control.Yaw_Output_Current,
        GIMBAL_YAW_MAX_CURRENT_A);
    float pitch_cmd_current = Gimbal_Clamp_Current(
        Gimbal_Config.pitch_direction * Gimbal_Control.Pitch_Output_Current,
        GIMBAL_PITCH_MAX_CURRENT_A);

    if ((Gimbal_Pitch_Motor_Angle <= GIMBAL_MANUAL_PITCH_MIN_RAD) && (pitch_cmd_current < 0.0f))
    {
        pitch_cmd_current = 0.0f;
    }
    else if ((Gimbal_Pitch_Motor_Angle >= GIMBAL_MANUAL_PITCH_MAX_RAD) && (pitch_cmd_current > 0.0f))
    {
        pitch_cmd_current = 0.0f;
    }

    RobStride_RS05_Output(&hfdcan2, &Gimbal_Yaw_Motor, yaw_cmd_current);
    RobStride_RS05_Output(&hfdcan2, &Gimbal_Pitch_Motor, pitch_cmd_current);

    /* 6. 到位保持判定或超时退出：无缝把归位后的目标同步给自稳模式 */
    uint32_t dt_ms = (uint32_t)(dt * 1000.0f + 0.5f);
    if (dt_ms == 0U)
    {
        dt_ms = 1U;
    }
    gimbal_home_elapsed_ms += dt_ms;

    uint8_t settled = (fabsf(gimbal_home_yaw_target) <= 1e-4f) &&
                      (fabsf(gimbal_home_pitch_target) <= 1e-4f) &&
                      (fabsf(gimbal_home_yaw_cont) <= GIMBAL_HOME_YAW_TOL_RAD) &&
                      (fabsf(pitch_world_now) <= GIMBAL_HOME_PITCH_TOL_RAD);
    if (settled)
    {
        gimbal_home_settle_ms += dt_ms;
    }
    else
    {
        gimbal_home_settle_ms = 0U;
    }

    if ((gimbal_home_settle_ms >= GIMBAL_HOME_SETTLE_MS) ||
        (gimbal_home_elapsed_ms >= GIMBAL_HOME_TIMEOUT_MS))
    {
        uint8_t timed_out = (gimbal_home_settle_ms < GIMBAL_HOME_SETTLE_MS) ? 1U : 0U;
        yaw_world_target_angle   = Gimbal_Config.gimbal_imu->Yaw;
        pitch_world_target_angle = timed_out ? pitch_world_now : 0.0f;
        yaw_world_target_synced  = 1U;
        /* Yaw 反馈将从编码器角切换为 IMU 世界角，复位 Yaw PID 历史避免微分尖峰；保留 Pitch PID 积分避免抬头/低头顿挫 */
        PID_Reset(&Gimbal_Control.PID_Yaw_Angle);
        PID_Reset(&Gimbal_Control.PID_Yaw_Speed);
        Gimbal_Stabilization_Sync_Target(&Gimbal_Stabilizer, &Gimbal_Motor_State);
        App_Gimbal_Cancel_Homing();
        return 0U;
    }

    return 1U;
}
