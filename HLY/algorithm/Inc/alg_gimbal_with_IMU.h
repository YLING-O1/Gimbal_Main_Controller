/**
 * @file alg_gimbal_with_IMU.h
 * @brief 基于底盘与云台 IMU 的电机角速度解算和串级控制接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 定义 Yaw、Pitch 两轴的角度环、速度环及速度和电流前馈状态。
 * 控制前须配置四个 PID，并将解算得到的电机角速度写入控制器反馈字段。
 */


#ifndef GIMBAL_ALG_GIMBAL_WITH_IMU_H
#define GIMBAL_ALG_GIMBAL_WITH_IMU_H

#include "alg_PID.h"
#include "alg_rotation_matrix.h"


/**
 * @brief 云台双轴串级 PID 控制器。
 *
 * 角度环输出与速度前馈相加形成速度环目标，速度环输出与电流前馈相加形成电机电流指令。
 */
typedef struct
{
    // Yaw轴控制器
    Struct_PID PID_Yaw_Angle;         /**< Yaw 角度环，输出角速度参考值。 */
    Struct_PID PID_Yaw_Speed;         /**< Yaw 速度环，输出反馈控制电流。 */

    // Pitch轴控制器
    Struct_PID PID_Pitch_Angle;       /**< Pitch 角度环，输出角速度参考值。 */
    Struct_PID PID_Pitch_Speed;       /**< Pitch 速度环，输出反馈控制电流。 */

    // 前馈控制量
    float Yaw_Feedforward_Omega;      /**< 叠加到 Yaw 速度环目标的角速度（rad/s）。 */
    float Yaw_Feedforward_Current;    /**< 叠加到 Yaw 速度环输出的前馈电流（A）。 */
    float Pitch_Feedforward_Omega;    /**< 叠加到 Pitch 速度环目标的角速度（rad/s）。 */
    float Pitch_Feedforward_Current;  /**< 叠加到 Pitch 速度环输出的前馈电流（A）。 */

    // 计算出的实际角速度 (Now_Omega)
    float Yaw_Now_Omega;              /**< Yaw 速度环使用的角速度反馈（rad/s）。 */
    float Pitch_Now_Omega;            /**< Pitch 速度环使用的角速度反馈（rad/s）。 */

    // 最终输出电流 (Output_Current)
    float Yaw_Output_Current;         /**< 叠加前馈后的 Yaw 电流指令（A）。 */
    float Pitch_Output_Current;       /**< 叠加前馈后的 Pitch 电流指令（A）。 */

} Struct_Gimbal_Controller;

/**
 * @brief 清零云台两轴反馈、前馈与输出电流。
 *
 * 本接口保留角度环和速度环的 PID 参数，调用方需单独配置各控制环。
 */
void Gimbal_Controller_Init(Struct_Gimbal_Controller *gimbal);
/**
 * @brief 根据双 IMU 和编码器解算两轴相对角速度。
 *
 * 将底盘与云台角速度投影到关节轴，扣除底盘运动后通过两个输出指针返回结果（rad/s）。
 */
void Calculate_Gimbal_Motor_Omega(Struct_IMU_Data *chassis_imu, Struct_IMU_Data *gimbal_imu,
                                  Struct_Gimbal_Encoder_Data *encoder_data, float *yaw_omega, float *pitch_omega);
/**
 * @brief 更新 Yaw 与 Pitch 串级 PID 输出。
 *
 * 调用前写入两轴角速度反馈。角度环输出叠加速度前馈，速度环输出叠加电流前馈。
 */
void Gimbal_Control_Loop(Struct_Gimbal_Controller *gimbal, float target_yaw_angle, float target_pitch_angle,
                         float now_yaw_angle, float now_pitch_angle);

#endif //GIMBAL_ALG_GIMBAL_WITH_IMU_H
