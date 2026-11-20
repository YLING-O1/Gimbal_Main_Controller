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
#include "dvc_BMI088.h"

typedef struct
{
    Struct_IMU_Data *gimbal_imu;
    Struct_IMU_Data *chassis_imu;
    Struct_Gimbal_Encoder_Data *gimbal_encoder;

    //机构处于规定零位时的反馈角度
    float angle_zero_yaw_motor;
    float angle_zero_pitch_motor;

    //方向系数（+1 或 -1）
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
extern Struct_BMI088_Data Gimbal_BMI088_Data;

extern Struct_Gimbal_RC_Input rc_input;

extern float yaw_joint_torque_per_amp;
extern float pitch_joint_torque_per_amp;

void App_Calculate_Encoder_Motor(Struct_App_Gimbal_Control_Config *config, Struct_Gimbal_Motor_State *motor_state);
void App_Gimbal_Init(void);
uint8_t App_Gimbal_TIM_TIM_PeriodElapsedCallback(const Struct_Gimbal_RC_Input *rc_input, float dt);

void App_Gimbal_Disable(void);
uint8_t App_Gimbal_Prepare_Recovery(const Struct_Gimbal_Motor_State *motor_state,
                                    uint8_t feedback_fresh,
                                    uint8_t stop_confirmed);
uint8_t App_Gimbal_Request_Mode(Enum_Gimbal_Stabilization_Mode requested_mode, uint8_t stop_confirmed);

#endif //GIMBAL_G4_APP_GIMBAL_H
