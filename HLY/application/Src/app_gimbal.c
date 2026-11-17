/**
 * @file app_gimbal.c
 * @brief 云台应用模块
 * @author YLING
 * @date 2026/11/15
 *
 *
 */


#include "alg_gimbal_with_IMU.h"
#include "alg_gimbal_compensation.h"
#include "alg_gimbal_stabilization.h"
#include "alg_rotation_matrix.h"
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

}

/**
 * @brief 更新云台反馈、自稳参考值并计算两轴控制电流
 * @param rc_input 本周期遥控器、鼠标输入
 * @param dt 本周期时长，单位 s，必须为有效正数
 * @return 1 表示完成计算，0 表示自稳更新失败
 */
uint8_t App_Gimbal_TIM_TIM_PeriodElapsedCallback(const Struct_Gimbal_RC_Input *rc_input, float dt)
{
    /* 默认清零，防止本周期失败或关闭补偿时沿用旧值。 */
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
