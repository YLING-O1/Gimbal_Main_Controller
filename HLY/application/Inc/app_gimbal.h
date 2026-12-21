/**
 * @file app_gimbal.h
 * @brief 云台应用层的反馈配置、共享状态和控制接口。
 * @author YLING
 * @date 2026/12/20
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

#define GIMBAL_MANUAL_PITCH_MIN_RAD     -0.0500f   /* Pitch 软下限位（物理硬限位 -0.000198 rad） */
#define GIMBAL_MANUAL_PITCH_MAX_RAD     0.3274f    /* Pitch 软上限位（物理硬限位  0.285271 rad） */

/* SA 从失能切到使能时的双轴归位参数 */
#define GIMBAL_HOME_YAW_SPEED_RAD_S     2.5f       /* Yaw 归位最大角速度（rad/s） */
#define GIMBAL_HOME_PITCH_SPEED_RAD_S   1.5f       /* Pitch 归位最大角速度（rad/s） */
#define GIMBAL_HOME_YAW_TOL_RAD         0.03f      /* Yaw 归位到位容差（rad，约 1.7°） */
#define GIMBAL_HOME_PITCH_TOL_RAD       0.02f      /* Pitch 归位到位容差（rad，约 1.1°） */
#define GIMBAL_HOME_SETTLE_MS           100U       /* 两轴同时在容差内的稳定保持时间（ms） */
#define GIMBAL_HOME_TIMEOUT_MS          3000U      /* 归位超时保护时间（ms） */

/**
 * @brief 云台反馈对象与关节角换算参数。
 *
 * 将电机反馈角减去机械零位，乘以方向系数后除以传动比，得到对应的关节角。
 * 若反馈已经是减速后的输出轴角度，应避免重复折算减速比。
 */
typedef struct
{
    Struct_IMU_Data *gimbal_imu;                 /**< 云台端 IMU 的采样值和姿态解算结果。 */
    Struct_IMU_Data *chassis_imu;                /**< 经 FDCAN3 更新的底盘 IMU 数据。 */
    Struct_Gimbal_Encoder_Data *gimbal_encoder;  /**< 保存换算后两轴机械角的编码器数据对象。 */

    //机构处于规定零位时的反馈角度
    float angle_zero_yaw_motor;                  /**< 机构处于偏航零位时的电机反馈角（rad）。 */
    float angle_zero_pitch_motor;                /**< 机构处于俯仰零位时的电机反馈角（rad）。 */

    //方向系数（+1 或 -1）
    //方向对了（负反馈）：手能明显感觉到电机在往右回顶，松手后云台会自己拉回原位。
    //方向反了（正反馈）：一碰云台（甚至刚上电没碰），电机不但不往回拉，反而顺着偏离方向自己加速一直转
    float yaw_direction;                         /**< Yaw 电机反馈方向与模型正方向的对应系数，取 +1 或 −1。 */
    float pitch_direction;                       /**< Pitch 电机反馈方向与模型正方向的对应系数，取 +1 或 −1。 */

    //传动比按反馈角度究竟属于哪根轴确定:
    //反馈轴与云台电机一比一转动:N = 1;反馈轴转5圈,电机转1圈:N = 5;
    //如果电机返回的已经是减速后输出轴角度，就不要重复除以电机内部减速比
    float yaw_ratio;                             /**< Yaw 反馈轴转角与关节转角的比值，须非零。 */
    float pitch_ratio;                           /**< Pitch 反馈轴转角与关节转角的比值，须非零。 */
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

/**
 * @brief 将两轴电机角度换算为云台机械角。
 *
 * 扣除零位后按方向系数与传动比换算，结果以 rad 同时写入编码器对象和电机状态。
 * 调用前须绑定编码器对象并配置非零传动比。
 */
void App_Calculate_Encoder_Motor(Struct_App_Gimbal_Control_Config *config, Struct_Gimbal_Motor_State *motor_state);
/**
 * @brief 初始化云台反馈、控制环与自稳参数。
 *
 * 绑定两路 IMU 和编码器，注册底盘接收回调并初始化温控、双轴 PID、方向系数与机械限位。
 */
void App_Gimbal_Init(void);
/**
 * @brief 更新云台机械角参考并计算两轴控制电流。
 *
 * 结合双 IMU 反馈、重力及阻力前馈执行串级 PID，结果保存在 Gimbal_Control 中，由调用方发送。
 * 周期 dt 以 s 为单位，自稳参考更新失败时返回零。
 */
uint8_t App_Gimbal_TIM_PeriodElapsedCallback(const Struct_Gimbal_RC_Input *rc_input, float dt);

/**
 * @brief 以云台 IMU 姿态为参考执行自稳并发送两轴电流。
 *
 * 首次同步时锁定当前姿态，随后积分更新 Yaw 目标并保持 Pitch 目标。
 * 叠加阻力前馈后对电流限幅，并禁止 Pitch 在限位处继续向外驱动。姿态未就绪或配置检查失败时请求零电流。
 */
uint8_t App_Gimbal_Stabilization(const Struct_Gimbal_RC_Input *input, float dt);
/**
 * @brief 根据遥控通道设置手动云台目标。
 *
 * CH3 映射为 Pitch 目标角，CH4 扣除中位死区后映射为 Yaw 角速度。
 * 失控或通道越界时将 Yaw 目标速度清零，并以当前 Pitch 角作为保持目标。
 */
void App_Gimbal_Manual(void);

/**
 * @brief 撤销云台自稳目标同步。
 *
 * 清除世界坐标系目标同步标志并使自稳器目标失效，下次进入自稳时按当前姿态重新同步。
 */
void App_Gimbal_Reset_Stabilization_Target(void);

/**
 * @brief 启动云台双轴归位流程（Yaw 朝向底盘正前方，Pitch 水平）。
 */
void App_Gimbal_Start_Homing(void);

/**
 * @brief 取消云台归位流程并复位内部状态。
 */
void App_Gimbal_Cancel_Homing(void);

/**
 * @brief 查询云台是否正处于归位阶段。
 *
 * @return 1 表示正在归位，0 表示未在归位。
 */
uint8_t App_Gimbal_Is_Homing(void);

/**
 * @brief 按固定周期执行双轴平滑归位并下发两轴电流。
 *
 * Yaw 沿最短路径回正至机械零位正前方，Pitch 平滑回正至水平位置。
 * 到位保持或超时后自动结束归位，并无缝交接给当前云台模式。
 *
 * @param dt 本周期控制时间间隔，单位 s（1 kHz 时传 0.001f）。
 * @return 1 表示归位仍在进行，0 表示归位已完成或已退出。
 */
uint8_t App_Gimbal_Homing(float dt);

#endif //GIMBAL_G4_APP_GIMBAL_H
