/**
 * @file app_gimbal.h
 * @brief 云台应用层的反馈配置、共享状态和控制接口。
 * @author YLING
 * @date 2026/11/20
 *
 * 定义 IMU、编码器和机械零位的配置，声明初始化、周期更新及停机恢复相关接口。
 */

#ifndef GIMBAL_G4_APP_GIMBAL_H
#define GIMBAL_G4_APP_GIMBAL_H

#include "alg_gimbal_compensation.h"
#include "alg_gimbal_stabilization.h"
#include "alg_rotation_matrix.h"
#include "alg_gimbal_with_IMU.h"

#define GIMBAL_MANUAL_YAW_DEADBAND_US   20      /* Yaw 摇杆中位死区（us） */
#define GIMBAL_MANUAL_YAW_MAX_OMEGA     3.0f    /* Yaw 手动最大角速度（rad/s） */

#define GIMBAL_MANUAL_PITCH_MIN_RAD     -0.015f   /* Pitch 软下限位（物理硬限位 -0.000198 rad） */
#define GIMBAL_MANUAL_PITCH_MAX_RAD     0.348f    /* Pitch 软上限位（物理硬限位  0.285271 rad） */

typedef struct
{
    Struct_IMU_Data *gimbal_imu;
    Struct_IMU_Data *chassis_imu;
    Struct_Gimbal_Encoder_Data *gimbal_encoder;

    //机构处于规定零位时的反馈角度
    float angle_zero_yaw_motor;
    float angle_zero_pitch_motor;

    //方向系数（+1 或 -1）
    //方向对了（负反馈）：手能明显感觉到电机在往右回顶，松手后云台会自己拉回原位。
    //方向反了（正反馈）：一碰云台（甚至刚上电没碰），电机不但不往回拉，反而顺着偏离方向自己加速一直转
    float yaw_direction;
    float pitch_direction;

    //传动比按反馈角度究竟属于哪根轴确定:
    //反馈轴与云台电机一比一转动:N = 1;反馈轴转5圈,电机转1圈:N = 5;
    //如果电机返回的已经是减速后输出轴角度，就不要重复除以电机内部减速比
    float yaw_ratio;
    float pitch_ratio;
} Struct_App_Gimbal_Control_Config;

extern Struct_App_Gimbal_Control_Config Gimbal_Config;
extern Struct_Gimbal_Motor_State Gimbal_Motor_State;
extern Struct_Gimbal_Controller Gimbal_Control;
extern Struct_Gimbal_Stabilization Gimbal_Stabilizer;
extern Struct_Gimbal_Comp_Torque gravity_torque;
extern Struct_Gimbal_Gravity_General_Config Gravity_Config;
extern Struct_Gimbal_Resist_Low_Config Yaw_Resist_Config;
extern Struct_Gimbal_Resist_Low_Config Pitch_Resist_Config;

extern Struct_Gimbal_RC_Input rc_input;

extern float yaw_joint_torque_per_amp;
extern float pitch_joint_torque_per_amp;

extern uint16_t ch3;
extern uint16_t ch4;

void App_Calculate_Encoder_Motor(Struct_App_Gimbal_Control_Config *config, Struct_Gimbal_Motor_State *motor_state);
void App_Gimbal_Init(void);
uint8_t App_Gimbal_TIM_PeriodElapsedCallback(const Struct_Gimbal_RC_Input *rc_input, float dt);

uint8_t App_Gimbal_Stabilization(const Struct_Gimbal_RC_Input *input, float dt);
void App_Gimbal_Manual(void);

void App_Gimbal_Reset_Stabilization_Target(void);

#endif //GIMBAL_G4_APP_GIMBAL_H
