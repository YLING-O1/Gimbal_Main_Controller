/**
 * @file app_launch_system.c
 * @brief 发射系统热量限制、拨弹目标生成及卡弹处理的应用实现。
 * @author YLING
 * @date 2026/11/15
 *
 * 组合调用 alg_heat_control、alg_heat_control_no_referee_system 和 alg_clear_malfunction。
 * 周期回调依据摩擦轮与拨弹电机状态设置拨弹目标，裁判热量通过独立接口更新。
 */

#include "app_launch_system.h"
#include "app_motor.h"
#include "alg_heat_control.h"
#include "alg_heat_control_no_referee_system.h"
#include "alg_PID.h"
#include "alg_slope_constrained_planner.h"
#include <math.h>

Struct_Clear_Malfunction_Config clear_malfunction_config = {0};
Struct_Clear_Malfunction clear_malfunction = {0};

Struct_Heat_Control heat_control = {0};
Struct_Heat_Control_No_Referee heat_estimator = {0};
Struct_Heat_Control_Config heat_config = {0};
Struct_Heat_Control_No_Referee_Config estimator_config = {0};

/* 左右摩擦轮共用同一个斜坡幅值规划器，保证双轮同步起转 */
static Struct_Slope friction_wheel_slope = {0};

/* 前台（App_Remote_Control）写、TIM6（App_Launch_System_Callback）读的单向控制标志 */
static volatile uint8_t shoot_enable = 0U;          /* 0: 发射关闭；1: 预热或开火 */
static volatile uint8_t shoot_fire_requested = 0U;  /* 0: 停火；1: 请求供弹开火 */

void App_Launch_System_Init(void)
{
    shoot_enable = 0U;
    shoot_fire_requested = 0U;

    Init_Slope(&friction_wheel_slope,
               SHOOT_FRICTION_SLOPE_STEP,
               SHOOT_FRICTION_SLOPE_STEP,
               Slope_First_TARGET);

    Heat_Control_Default_Config(&heat_config);
    heat_config.Ammo_Heat = 10.0f;//热量控制用它计算可持续弹频，例如冷却为 30/秒 时，平衡弹频为 30÷10=3 发/秒
    heat_config.Ceasefire_Margin = 20.0f;//剩余热量空间小于 20 时，将允许弹频设为 0
    heat_config.Slowdown_Margin = 50.0f;//剩余热量空间低于 50、但尚未达到停火条件时，进入降频计算
    heat_config.Referee_Timeout_ms = 200U;//超过 200 ms 没有更新，算法改用本地估算数据；不是直接停火
    if (!Heat_Control_Init(&heat_control, &heat_config))
    {
        /* 初始化失败：配置参数不合法，退出初始化函数。 */
        return;
    }

    Heat_Control_No_Referee_Default_Config(&estimator_config);
    estimator_config.Ammo_Heat = 10.0f;//摩擦轮检测算法每确认发出一发弹丸，就给估算热量增加 10
    estimator_config.Heat_Limit_Max = 260.0f;//无裁判情况下使用的热量上限。组合调用时，将它传给热量控制算法，用于计算剩余热量空间
    estimator_config.Heat_CD = 30.0f;//每秒减少 30 热量。按每 1 ms 调用一次计算，相当于每次减少 0.03，最低降到 0
    /* 关键：与开火门控转速保持一致，避免默认 695 rad/s 与你的实际摩擦轮转速不匹配 */
    estimator_config.Friction_Ready_Omega = SHOOT_FRICTION_READY_OMEGA;
    if (!Heat_Control_No_Referee_Init(&heat_estimator, &estimator_config))
    {
        /* 初始化失败：配置参数不合法，退出初始化函数。 */
        return;
    }

    Clear_Malfunction_Default_Config(&clear_malfunction_config);
    clear_malfunction_config.Current_High = 4000.0f;
    clear_malfunction_config.Current_Low = 3000.0f;

    if (!Clear_Malfunction_Init(&clear_malfunction, &clear_malfunction_config))
    {
        /* 配置不合法，保持拨弹电机停止。 */
        DJI_M2006_Set_Target_Omega(&Feeding_Disc_Motor, 0.0f);
    }

}

/* ==================== 前台调用接口（在 App_Remote_Control 中调用） ==================== */

/**
 * @brief 发射机构关闭函数（对应 SC_State == SHOOT_STOP 或整车失能）
 * @details
 *   1. 复位卡弹检测与反转解卡状态机，防止下次开火残留解卡动作；
 *   2. 拨弹盘（M2006）：目标速度与目标力矩清零，速度低于阈值后切零力矩卸力（防堵转持续发热，未停稳前主动刹停防溜弹）；
 *   3. 左右摩擦轮（M3508）：Target_Omega 置 0（同步通知热量/发射模块 friction_enabled = 0），
 *      并切到零转矩模式自由滑行停机，避免大反向电流急刹冲击电源母线；
 *   4. 清空三个电机的 PID 积分与历史状态。
 */
void App_Shoot_Stop(void)
{
    shoot_fire_requested = 0U;
    shoot_enable = 0U;

    // /* 1. 复位卡弹处理状态机 */
    // if (clear_malfunction.Initialized != 0U)
    // {
    //     Clear_Malfunction_Reset(&clear_malfunction);
    // }
    //
    // /* 2. 停止拨弹盘电机（M2006） */
    // DJI_M2006_Set_Target_Omega(&Feeding_Disc_Motor, 0.0f);
    // DJI_M2006_Set_Target_Torque(&Feeding_Disc_Motor, 0.0f);
    //
    // /* 转速还没停稳（> 0.5 rad/s）时先用速度环主动刹停防止多溜出一发弹丸；停稳后切零力矩卸力 */
    // if ((Feeding_Disc_Motor_Omega > 0.5f) || (Feeding_Disc_Motor_Omega < -0.5f))
    // {
    //     DJI_M2006_Set_Control_Method(&Feeding_Disc_Motor, Control_Method_OMEGA);
    // }
    // else
    // {
    //     DJI_M2006_Set_Control_Method(&Feeding_Disc_Motor, Control_Method_TORQUE);
    //     PID_Reset(&Feeding_Disc_Motor.PID_Omega);
    //     PID_Reset(&Feeding_Disc_Motor.PID_Angle);
    // }
    //
    // /* 3. 关闭左右摩擦轮电机（M3508）
    //  *    必须先把 Target_Omega 清零：app_launch_system.c 中靠 Target_Omega 判断 friction_enabled；
    //  *    再切到 Control_Method_TORQUE 输出 0 力矩让摩擦轮自由滑行停转，避免高速反向急刹反冲母线电压。
    //  *    （注意：不要用 Control_Method_OPENLOOP，你的 dvc_DJI_M3508.c 里 OPENLOOP 分支是空的，不会清零 Out）
    //  */
    // DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Left, 0.0f);
    // DJI_M3508_Set_Target_Torque(&Friction_Wheel_Motor_Left, 0.0f);
    // DJI_M3508_Set_Control_Method(&Friction_Wheel_Motor_Left, Control_Method_TORQUE);
    // PID_Reset(&Friction_Wheel_Motor_Left.PID_Omega);
    //
    // DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Right, 0.0f);
    // DJI_M3508_Set_Target_Torque(&Friction_Wheel_Motor_Right, 0.0f);
    // DJI_M3508_Set_Control_Method(&Friction_Wheel_Motor_Right, Control_Method_TORQUE);
    // PID_Reset(&Friction_Wheel_Motor_Right.PID_Omega);
}

/**
 * @brief 发射机构预热（对应 SHOOT_READY）
 * @details 开启左右摩擦轮进入速度闭环；关闭供弹请求（不发射）。
 */
void App_Shoot_Ready(void)
{
    shoot_fire_requested = 0U;
    shoot_enable = 1U;

    // Shoot_Fire_Requested = 0U;
    //
    // /* 1. 开启左右摩擦轮（切回速度闭环并下发相反方向的目标转速） */
    // DJI_M3508_Set_Control_Method(&Friction_Wheel_Motor_Left, Control_Method_OMEGA);
    // DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Left,
    //                            SHOOT_FRICTION_LEFT_DIR * SHOOT_FRICTION_TARGET_OMEGA);
    //
    // DJI_M3508_Set_Control_Method(&Friction_Wheel_Motor_Right, Control_Method_OMEGA);
    // DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Right,
    //                            SHOOT_FRICTION_RIGHT_DIR * SHOOT_FRICTION_TARGET_OMEGA);
    //
    // /* 2. 预热阶段禁止供弹：复位卡弹状态机，拨弹盘刹停后切零力矩卸力 */
    // if (clear_malfunction.Initialized != 0U)
    // {
    //     Clear_Malfunction_Reset(&clear_malfunction);
    // }
    //
    // DJI_M2006_Set_Target_Omega(&Feeding_Disc_Motor, 0.0f);
    // DJI_M2006_Set_Target_Torque(&Feeding_Disc_Motor, 0.0f);
    //
    // if ((Feeding_Disc_Motor_Omega > 0.5f) || (Feeding_Disc_Motor_Omega < -0.5f))
    // {
    //     DJI_M2006_Set_Control_Method(&Feeding_Disc_Motor, Control_Method_OMEGA);
    // }
    // else
    // {
    //     DJI_M2006_Set_Control_Method(&Feeding_Disc_Motor, Control_Method_TORQUE);
    //     PID_Reset(&Feeding_Disc_Motor.PID_Omega);
    //     PID_Reset(&Feeding_Disc_Motor.PID_Angle);
    // }
}

/**
 * @brief 发射机构开启/开火（对应 SHOOT_FIRE）
 * @details 保持左右摩擦轮高速旋转并置位开火请求；
 *          真正的转速门控、热量限频与卡弹反转由 TIM6 的 App_Launch_System_Callback() 每 1 ms 统一执行。
 */
void App_Shoot_Fire(void)
{
    shoot_enable = 1U;
    shoot_fire_requested = 1U;
}

/* ==================== 拨弹盘执行与 1 ms 周期回调（在 TIM6 中调用） ==================== */

/**
 * @brief 拨弹盘安全停转辅助函数（未停稳前主动刹停防溜弹，停稳后切零力矩卸力防发热）
 */
static void App_Feeding_Disc_Stop_Motor(void)
{
    DJI_M2006_Set_Target_Omega(&Feeding_Disc_Motor, 0.0f);
    DJI_M2006_Set_Target_Torque(&Feeding_Disc_Motor, 0.0f);

    if ((Feeding_Disc_Motor_Omega > 0.5f) || (Feeding_Disc_Motor_Omega < -0.5f))
    {
        DJI_M2006_Set_Control_Method(&Feeding_Disc_Motor, Control_Method_OMEGA);
    }
    else
    {
        DJI_M2006_Set_Control_Method(&Feeding_Disc_Motor, Control_Method_TORQUE);
        PID_Reset(&Feeding_Disc_Motor.PID_Omega);
        PID_Reset(&Feeding_Disc_Motor.PID_Angle);
    }
}

/**
 * @brief 根据卡弹状态设置拨弹电机的控制模式和目标（自动适配 SHOOT_FEEDING_DIR 正反转方向）
 * @param target_omega 非负供弹角速度幅值（rad/s），0 表示停止供弹
 */
void App_Feeding_Disc_Set_Motor(float target_omega)
{
    if (Clear_Malfunction_Should_Reverse(&clear_malfunction))
    {
        /* 卡弹：切换角度控制，退回算法记录的反转目标位置（乘以方向系数还原为电机编码器角） */
        DJI_M2006_Set_Control_Method(&Feeding_Disc_Motor, Control_Method_ANGLE);
        float reverse_target_angle = SHOOT_FEEDING_DIR * Clear_Malfunction_Get_Reverse_Target_Angle(&clear_malfunction);
        DJI_M2006_Set_Target_Angle(&Feeding_Disc_Motor, reverse_target_angle);
    }
    else if (target_omega > 0.000001f)
    {
        /* 正常正向供弹：切速度环 */
        DJI_M2006_Set_Control_Method(&Feeding_Disc_Motor, Control_Method_OMEGA);
        DJI_M2006_Set_Target_Omega(&Feeding_Disc_Motor, SHOOT_FEEDING_DIR * target_omega);
    }
    else
    {
        /* 停火或热量受限：先刹停后卸力 */
        App_Feeding_Disc_Stop_Motor();
    }
}

/**
 * @brief 在 TIM6（1 ms）中统一执行摩擦轮斜坡软启动与停机零力矩滑行
 */
static void App_Friction_Wheel_Slope_Update(void)
{
    uint8_t both_online =
        (DJI_M3508_Get_CAN_Motor_Status(&Friction_Wheel_Motor_Left)  == Motor_Status_Enable) &&
        (DJI_M3508_Get_CAN_Motor_Status(&Friction_Wheel_Motor_Right) == Motor_Status_Enable);

    if ((shoot_enable != 0U) && both_online)
    {
        /* 1. 共用斜坡规划统一幅值（0 -> SHOOT_FRICTION_TARGET_OMEGA） */
        Set_Slope_Target(&friction_wheel_slope, SHOOT_FRICTION_TARGET_OMEGA);
        Slope_TIM_Calculate_PeriodElapsedCallback(&friction_wheel_slope);
        float planned_omega = Get_Slope_Out(&friction_wheel_slope);

        /* 2. 左右轮同拍下发相反方向、相同幅值的目标角速度 */
        DJI_M3508_Set_Control_Method(&Friction_Wheel_Motor_Left, Control_Method_OMEGA);
        DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Left,
                                   SHOOT_FRICTION_LEFT_DIR * planned_omega);

        DJI_M3508_Set_Control_Method(&Friction_Wheel_Motor_Right, Control_Method_OMEGA);
        DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Right,
                                   SHOOT_FRICTION_RIGHT_DIR * planned_omega);
    }
    else
    {
        /* 停机或任一摩擦轮掉线：切零力矩自由滑行，防高速反冲母线 */
        DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Left, 0.0f);
        DJI_M3508_Set_Target_Torque(&Friction_Wheel_Motor_Left, 0.0f);
        DJI_M3508_Set_Control_Method(&Friction_Wheel_Motor_Left, Control_Method_TORQUE);
        PID_Reset(&Friction_Wheel_Motor_Left.PID_Omega);

        DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Right, 0.0f);
        DJI_M3508_Set_Target_Torque(&Friction_Wheel_Motor_Right, 0.0f);
        DJI_M3508_Set_Control_Method(&Friction_Wheel_Motor_Right, Control_Method_TORQUE);
        PID_Reset(&Friction_Wheel_Motor_Right.PID_Omega);

        /* 滑行期间同步斜坡当前值，确保停稳后从 0 起转、滑行中途重启则无缝接续不反刹 */
        float coast_omega = 0.5f * (fabsf(Friction_Wheel_Motor_Left_Omega) +
                                    fabsf(Friction_Wheel_Motor_Right_Omega));
        if (coast_omega < 1.0f)
        {
            coast_omega = 0.0f;
        }
        else if (coast_omega > SHOOT_FRICTION_TARGET_OMEGA)
        {
            coast_omega = SHOOT_FRICTION_TARGET_OMEGA;
        }

        friction_wheel_slope.Out          = coast_omega;
        friction_wheel_slope.Now_Planning = coast_omega;
        friction_wheel_slope.Now_Real     = coast_omega;
        Set_Slope_Target(&friction_wheel_slope, 0.0f);
    }
}

/**
 * @brief 发射系统 1 ms 周期回调（放在 TIM6 中断，位于 M2006 PID 之前）
 */
void App_Launch_System_Callback(void)
{
    float cooling_rate;

    /* 0. 先更新摩擦轮斜坡目标 / 停机滑行（必须位于下面的 friction_enabled 判断和 M3508 PID 之前） */
    App_Friction_Wheel_Slope_Update();

    if (Heat_Control_Referee_Is_Valid(&heat_control))
    {
        cooling_rate = heat_control.Referee.Heat_CD;
    }
    else
    {
        cooling_rate = heat_estimator.Config.Heat_CD;
    }

    /* 1. 摩擦轮命令已开启且两台 M3508 均在线 */
    uint8_t friction_enabled =
        (shoot_enable != 0U) &&
        (fabsf(DJI_M3508_Get_Target_Omega(&Friction_Wheel_Motor_Left))  > 0.000001f) &&
        (fabsf(DJI_M3508_Get_Target_Omega(&Friction_Wheel_Motor_Right)) > 0.000001f) &&
        (DJI_M3508_Get_CAN_Motor_Status(&Friction_Wheel_Motor_Left)     == Motor_Status_Enable) &&
        (DJI_M3508_Get_CAN_Motor_Status(&Friction_Wheel_Motor_Right)    == Motor_Status_Enable);

    /* 2. 无论是否开火，每 1 ms 都更新无裁判热量估算（保证停火后热量持续按冷却率下降） */
    Heat_Control_No_Referee_TIM_1ms_Update(&heat_estimator,
                                           Friction_Wheel_Motor_Left_Omega,
                                           Friction_Wheel_Motor_Right_Omega,
                                           Friction_Wheel_Motor_Left_Torque,
                                           Friction_Wheel_Motor_Right_Torque,
                                           friction_enabled,
                                           cooling_rate);

    /* 3. 摩擦轮实际转速就绪判断（带滞回：达到 READY 才放行，跌破 60% 目标才急停拨弹） */
    // uint8_t friction_speed_ready =
    //     friction_enabled &&
    //     (fabsf(Friction_Wheel_Motor_Left_Omega)  >= SHOOT_FRICTION_READY_OMEGA) &&
    //     (fabsf(Friction_Wheel_Motor_Right_Omega) >= SHOOT_FRICTION_READY_OMEGA);

    static uint8_t friction_ready_latched = 0U;
    float left_abs_omega  = fabsf(Friction_Wheel_Motor_Left_Omega);
    float right_abs_omega = fabsf(Friction_Wheel_Motor_Right_Omega);

    if (!friction_enabled)
    {
        friction_ready_latched = 0U;
    }
    else if (!friction_ready_latched)
    {
        if ((left_abs_omega  >= SHOOT_FRICTION_READY_OMEGA) &&
            (right_abs_omega >= SHOOT_FRICTION_READY_OMEGA))
        {
            friction_ready_latched = 1U;
        }
    }
    else
    {
        float stall_omega = SHOOT_FRICTION_TARGET_OMEGA * 0.60f;
        if ((left_abs_omega < stall_omega) || (right_abs_omega < stall_omega))
        {
            friction_ready_latched = 0U;
        }
    }
    uint8_t friction_speed_ready = friction_ready_latched;

    /* 4. 根据遥控开火请求与摩擦轮就绪状态，经热量控制算法算出本周期允许弹频 */
    float requested_frequency = (shoot_fire_requested && friction_speed_ready) ? SHOOT_REQUEST_FREQ_HZ : 0.0f;

    Heat_Control_TIM_1ms_Update(&heat_control,
                                requested_frequency,
                                Heat_Control_No_Referee_Get_Estimated_Heat(&heat_estimator),
                                heat_estimator.Config.Heat_Limit_Max,
                                heat_estimator.Config.Heat_CD);

    float allowed_frequency = Heat_Control_Get_Allowed_Frequency(&heat_control);
    float target_omega = allowed_frequency * 6.28318530718f / (float)ammo_num_per_round;

    /* 5. 卡弹检测与反转解卡状态机（driver_enabled == 0 时内部会自动复位状态机） */
    uint8_t driver_enabled =
        friction_speed_ready &&
        (DJI_M2006_Get_CAN_Motor_Status(&Feeding_Disc_Motor) == Motor_Status_Enable) &&
        (clear_malfunction.Initialized != 0U) &&
        (heat_control.Initialized != 0U) &&
        (heat_estimator.Initialized != 0U);

    uint8_t driver_advancing = driver_enabled && (allowed_frequency > 0.000001f);

    /* 传入 SHOOT_FEEDING_DIR * Angle，确保无论拨弹盘正反装，卡弹反转都是往回退 */
    Clear_Malfunction_TIM_1ms_Update(&clear_malfunction,
                                     Feeding_Disc_Motor_Torque,
                                     SHOOT_FEEDING_DIR * Feeding_Disc_Motor_Angle,
                                     driver_advancing,
                                     driver_enabled);

    /* 6. 统一下发拨弹盘 M2006 控制指令 */
    if (driver_enabled)
    {
        App_Feeding_Disc_Set_Motor(target_omega);
    }
    else
    {
        App_Feeding_Disc_Stop_Motor();
    }
}

/**
 * @brief 将新收到的裁判热量数据交给热量控制算法
 * @param now_heat 当前枪口热量
 * @param heat_limit 热量上限
 * @param heat_cd 每秒冷却值
 * @note 只在获得一组新的有效裁判数据后调用
 */
void App_Launch_System_Update_Referee(float now_heat, float heat_limit, float heat_cd)
{
    Heat_Control_Update_Referee_Data(&heat_control, now_heat, heat_limit, heat_cd);
}

/**
 * @brief 设置是否允许使用裁判系统热量数据
 * @param trusted 非零表示允许使用，0 表示使用本地估算
 */
void App_Launch_System_Set_Referee_Trusted(uint8_t trusted)
{
    Heat_Control_Set_Referee_Trusted(&heat_control, trusted);
}
