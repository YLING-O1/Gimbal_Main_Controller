/**
 * @file app_motor.h
 * @brief 摩擦轮、拨弹盘与 RS05 云台电机的状态及应用控制接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 声明各电机对象、反馈变量、电流限幅和 FDCAN2 接收回调。
 * 目标角度使用 rad，角速度使用 rad/s，云台电流使用 A。
 */
#ifndef GIMBAL_G4_APP_MOTOR_H
#define GIMBAL_G4_APP_MOTOR_H

#include "drv_can.h"
#include "dvc_DJI_M3508.h"
#include "dvc_DJI_M2006.h"
#include "dvc_RobStride_RS05.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RS05_FEEDBACK_TIMEOUT_MS 100U

/* RS05 电流指令最终安全上限（单位 A，电机协议上限 ±16 A，建议按实车留余量） */
#define GIMBAL_YAW_MAX_CURRENT_A    10.0f
#define GIMBAL_PITCH_MAX_CURRENT_A  10.0f

extern Struct_RM_Motor_M3508 Friction_Wheel_Motor_Left;
extern Struct_RM_Motor_M3508 Friction_Wheel_Motor_Right;
extern Struct_RM_Motor_M2006 Feeding_Disc_Motor;
extern Struct_RobStride_Motor_RS05 Gimbal_Yaw_Motor;
extern Struct_RobStride_Motor_RS05 Gimbal_Pitch_Motor;

extern float Friction_Wheel_Motor_Left_Torque;
extern float Friction_Wheel_Motor_Left_Omega;

extern float Friction_Wheel_Motor_Right_Torque;
extern float Friction_Wheel_Motor_Right_Omega;

extern float Feeding_Disc_Motor_Torque;
extern float Feeding_Disc_Motor_Omega;
extern float Feeding_Disc_Motor_Angle;

extern float Gimbal_Yaw_Motor_Torque;
extern float Gimbal_Yaw_Motor_Omega;
extern float Gimbal_Yaw_Motor_Angle;

extern float Gimbal_Pitch_Motor_Torque;
extern float Gimbal_Pitch_Motor_Omega;
extern float Gimbal_Pitch_Motor_Angle;

/**
 * @brief RS05 电机启动阶段标识。
 *
 * 用于区分停止、设置模式、请求使能、等待反馈与运行阶段。
 */
typedef enum
{
    RS05_START_STOP,           /**< 停止状态。 */
    RS05_START_SET_MODE,       /**< 设置电机运行模式。 */
    RS05_START_ENABLE,         /**< 请求电机使能。 */
    RS05_START_WAIT_FEEDBACK,  /**< 等待使能后的电机反馈。 */
    RS05_START_RUNNING         /**< 已进入运行阶段。 */
} RS05_StartStep;

/**
 * @brief RS05 启动阶段与反馈记录。
 *
 * 将使能前的反馈记录与使能时刻分开保存，便于判断使能后是否收到新的运行反馈。
 */
typedef struct
{
    RS05_StartStep step;              /**< 当前所处的启动阶段。 */
    uint32_t feedback_before_enable;  /**< 发出使能请求前保存的反馈记录。 */
    uint32_t enable_tick;             /**< 发出使能请求时的系统节拍。 */
    volatile uint32_t feedback_tick;  /**< 最近一次收到反馈时记录的节拍。 */
    volatile uint8_t running_ok;      /**< 运行确认标志，非零表示已确认运行。 */
} RS05_StartState;

/**
 * @brief 对云台电流指令做对称限幅。
 *
 * 输入和上限单位为 A，abs_max 应为非负有限值。电流指令为 NaN 或无穷大时返回零。
 */
float Gimbal_Clamp_Current(float value, float abs_max);
/**
 * @brief 初始化 FDCAN2、发射机构电机与双轴云台电机。
 *
 * 注册反馈回调，配置两侧摩擦轮、拨弹盘和双轴 RS05 的 PID，再向 RS05 请求电流模式和使能。
 * 初始化包含阻塞延时，应在系统节拍正常运行的前台执行。
 */
void App_Gimbal_Motor_Init(void);
/**
 * @brief 分发 FDCAN2 电机反馈并更新应用层缓存。
 *
 * 按标准帧 ID 区分两侧摩擦轮与拨弹盘，按扩展帧中的主机和电机 ID 区分两轴 RS05。
 */
void App_Gimbal_Motor_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer);
/**
 * @brief 写入发射机构和手动云台的电机目标。
 *
 * 设置两侧摩擦轮、拨弹盘及 Yaw 的目标角速度（rad/s）和 Pitch 目标角（rad）。
 * 当前实现未使用 gimbal_yaw_motor_angle，电机计算与发送由周期任务处理。
 */
void App_Gimbal_Motor_Run(float friction_wheel_motor_left_target_omega,
                          float  friction_wheel_motor_right_target_omega,
                          float feeding_disc_motor_target_omega,
                          float gimbal_yaw_motor_omega,
                          float gimbal_yaw_motor_angle,
                          float gimbal_pitch_motor_angle);

#ifdef __cplusplus
}
#endif
#endif /* GIMBAL_G4_APP_MOTOR_H */
