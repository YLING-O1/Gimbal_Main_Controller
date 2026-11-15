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
#include "stm32g4xx_hal.h"
#include <math.h>
#include <stddef.h>

Struct_Clear_Malfunction_Config clear_malfunction_config = {0};
Struct_Clear_Malfunction clear_malfunction = {0};

Struct_Heat_Control heat_control = {0};
Struct_Heat_Control_No_Referee heat_estimator = {0};
Struct_Heat_Control_Config heat_config = {0};
Struct_Heat_Control_No_Referee_Config estimator_config = {0};

void App_Launch_System_Init(void)
{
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

/**
 * @brief 根据卡弹状态设置拨弹电机的控制模式和目标
 * @param target_omega 正常供弹目标角速度，单位 rad/s；正常分支传 0 停止拨弹
 * @note 在卡弹状态更新之后、拨弹电机 PID 计算之前调用
 */
void App_Feeding_Disc_Set_Motor(float target_omega)
{
    if (Clear_Malfunction_Should_Reverse(&clear_malfunction))
    {
        /* 卡弹：切换角度控制，退回算法记录的反转目标位置。 */
        DJI_M2006_Set_Control_Method(&Feeding_Disc_Motor, Control_Method_ANGLE);

        float reverse_target_angle = Clear_Malfunction_Get_Reverse_Target_Angle(&clear_malfunction);

        DJI_M2006_Set_Target_Angle(&Feeding_Disc_Motor, reverse_target_angle);
    }
    else
    {
        /* 正常或解卡结束：切换速度控制，执行供弹指令。 */
        DJI_M2006_Set_Control_Method(&Feeding_Disc_Motor, Control_Method_OMEGA);

        DJI_M2006_Set_Target_Omega(&Feeding_Disc_Motor, target_omega);
    }
}

void App_Launch_System_Callback(void)
{
    float cooling_rate;

    if (Heat_Control_Referee_Is_Valid(&heat_control))
    {
        /* 裁判数据可信且未超时，使用裁判给出的每秒冷却值。 */
        cooling_rate = heat_control.Referee.Heat_CD;
    }
    else
    {
        /* 无裁判数据、不可信或已超时，使用本地配置的冷却值。 */
        cooling_rate = heat_estimator.Config.Heat_CD;
    }

    /* 左右摩擦轮通常方向相反，因此取绝对值。 */
    uint8_t friction_enabled =(fabsf(DJI_M3508_Get_Target_Omega(&Friction_Wheel_Motor_Left)) > 0.000001f) &&
                              (fabsf(DJI_M3508_Get_Target_Omega(&Friction_Wheel_Motor_Right)) > 0.000001f) &&
                              (DJI_M3508_Get_CAN_Motor_Status(&Friction_Wheel_Motor_Left) == Motor_Status_Enable) &&
                              (DJI_M3508_Get_CAN_Motor_Status(&Friction_Wheel_Motor_Right) == Motor_Status_Enable);
    Heat_Control_No_Referee_TIM_1ms_Update(&heat_estimator,
                                           Friction_Wheel_Motor_Left_Omega,
                                           Friction_Wheel_Motor_Right_Omega,
                                           Friction_Wheel_Motor_Left_Torque,
                                           Friction_Wheel_Motor_Right_Torque,
                                           friction_enabled, cooling_rate);

    // /* fire_requested 是供弹请求标志，需要接入你的遥控或按键指令。 */
    // float requested_frequency = fire_requested ? 3.0f : 0.0f;

    Heat_Control_No_Referee_Get_Estimated_Heat(&heat_estimator);
    Heat_Control_TIM_1ms_Update(&heat_control, 3.0f,
                                Heat_Control_No_Referee_Get_Estimated_Heat(&heat_estimator),
                                heat_estimator.Config.Heat_Limit_Max, heat_estimator.Config.Heat_CD);

    float allowed_frequency = Heat_Control_Get_Allowed_Frequency(&heat_control);
    //ammo_num_per_round 是拨弹盘每转供弹数，必须大于 0；有额外传动时还要计入传动比
    float target_omega = allowed_frequency * 6.28318530718f / ammo_num_per_round;

    /* 当前使用：摩擦轮开启且在线、拨弹电机在线、算法初始化成功。 */
    uint8_t driver_enabled = friction_enabled && (DJI_M2006_Get_CAN_Motor_Status(&Feeding_Disc_Motor) ==
                             Motor_Status_Enable) && clear_malfunction.Initialized &&
                             heat_control.Initialized && heat_estimator.Initialized;
    /* 热量限制之后，是否仍然请求正向供弹。 */
    uint8_t driver_advancing = driver_enabled && (allowed_frequency > 0.000001f);

    Clear_Malfunction_TIM_1ms_Update(&clear_malfunction, Feeding_Disc_Motor_Torque,
                                     Feeding_Disc_Motor_Angle, driver_advancing, driver_enabled);

    /* 再根据更新后的卡弹状态设置电机目标。 */
    if (driver_enabled)
    {
        App_Feeding_Disc_Set_Motor(target_omega);
    }
    else
    {
        /* 不允许运行时输出零转矩，避免继续执行反转或速度控制。 */
        DJI_M2006_Set_Control_Method(&Feeding_Disc_Motor, Control_Method_TORQUE);
        DJI_M2006_Set_Target_Torque(&Feeding_Disc_Motor, 0.0f);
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
