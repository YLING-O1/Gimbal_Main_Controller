/**
 * @file alg_gimbal_stabilization.h
 * @brief 二自由度云台视线自稳的配置、输入和目标生成接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 定义操作输入、底盘运动补偿模式、机械角限位及角度和角速度目标。
 * 角度使用 rad、角速度使用 rad/s、时间使用 s；控制使能或模式切换时应同步目标角。
 */

#ifndef GIMBAL_ALG_GIMBAL_STABILIZATION_H
#define GIMBAL_ALG_GIMBAL_STABILIZATION_H

#include <stdint.h>
#include "alg_rotation_matrix.h"

/**
 * @brief 云台自稳的底盘运动补偿模式。
 *
 * 两种模式都计算 Pitch 补偿，区别在于 Yaw 补偿是否考虑俯仰角引起的水平角速度耦合。两轴机构无法独立补偿横滚。
 */
typedef enum
{
    Gimbal_Stabilization_Mode_BASIC = 0,          /**< 基础补偿，Yaw 轴仅抵消底盘 Z 轴角速度。 */
    Gimbal_Stabilization_Mode_LINE_OF_SIGHT = 1,  /**< 视线自稳，Yaw 轴还补偿底盘水平角速度的耦合分量。 */
} Enum_Gimbal_Stabilization_Mode;

/**
 * @brief 云台输入灵敏度、控制周期与关节限位。
 *
 * 对摇杆和鼠标分别应用死区与增益，合成补偿后的角速度先受速度限幅约束，再按机械角限位修正。
 */
typedef struct
{
    float kx1;                                          /**< 摇杆每单位水平输入对应的 Yaw 角速度（rad/s）。 */
    float kx2;                                          /**< 鼠标每单位水平输入对应的 Yaw 角速度（rad/s）。 */
    float ky1;                                          /**< 摇杆垂直输入的 Pitch 增益，合成后取反（rad/s 每输入单位）。 */
    float ky2;                                          /**< 鼠标垂直输入的 Pitch 增益，合成后取反（rad/s 每输入单位）。 */
    float dt;                                           /**< 目标角积分使用的控制周期（s），例如 0.001 表示 1 ms。 */

    float rc_deadband;                                  /**< 摇杆中位死区，按摇杆原始单位计，非正值表示关闭。 */
    float mouse_deadband;                               /**< 鼠标输入死区，按鼠标原始单位计，非正值表示关闭。 */

    float yaw_omega_limit;                              /**< Yaw 参考角速度的幅值上限（rad/s），非正值表示不限幅。 */
    float pitch_omega_limit;                            /**< Pitch 参考角速度的幅值上限（rad/s），非正值表示不限幅。 */

    float yaw_angle_min;                                /**< Yaw 目标机械角下限（rad）。 */
    float yaw_angle_max;                                /**< Yaw 目标机械角上限（rad）。 */
    float pitch_angle_min;                              /**< Pitch 目标机械角下限（rad）。 */
    float pitch_angle_max;                              /**< Pitch 目标机械角上限（rad）。 */

    uint8_t yaw_angle_limit_enable;                     /**< 非零时启用 Yaw 机械角限位。 */
    uint8_t pitch_angle_limit_enable;                   /**< 非零时启用 Pitch 机械角限位。 */

    Enum_Gimbal_Stabilization_Mode stabilization_mode;  /**< 当前使用的底盘运动补偿模式。 */
} Struct_Gimbal_Config;

/**
 * @brief 遥控器与鼠标输入。
 *
 * 这里保存原始输入量。若鼠标数据是每个遥控数据包的位移增量，上层应确保同一个增量只使用一次。
 * 也可以由上层先换算为连续的角速度指令，再按对应增益送入控制器。
 */
typedef struct
{
    float rc_rx;    /**< 摇杆水平输入，当前自稳模式取 CH4 相对中位的偏移量（µs）。 */
    float rc_ry;    /**< 摇杆垂直输入，参与 Pitch 角速度计算。 */
    float mouse_x;  /**< 鼠标水平方向输入，参与 Yaw 角速度计算。 */
    float mouse_y;  /**< 鼠标垂直方向输入，参与 Pitch 角速度计算。 */
} Struct_Gimbal_RC_Input;

/**
 * @brief 两轴云台当前机械角。
 *
 * 两个角度均应已校正编码器零偏、安装方向和传动比。Yaw 相对底盘，Pitch 相对偏航机构。
 */
typedef struct
{
    float yaw_angle;    /**< Yaw 关节当前机械角 α（rad）。 */
    float pitch_angle;  /**< Pitch 关节当前机械角 β（rad）。 */
} Struct_Gimbal_Motor_State;

/**
 * @brief 云台自稳的角速度分量与目标角。
 *
 * 操作输入和底盘补偿相加并限幅后，既用于更新目标角，也作为串级控制的速度前馈。
 */
typedef struct
{
    float yaw_target_omega;    /**< 操作输入产生的 Yaw 目标角速度（rad/s）。 */
    float pitch_target_omega;  /**< 操作输入产生的 Pitch 目标角速度（rad/s）。 */

    float yaw_comp_omega;      /**< 抵消底盘运动的 Yaw 补偿角速度（rad/s）。 */
    float pitch_comp_omega;    /**< 抵消底盘运动的 Pitch 补偿角速度（rad/s）。 */

    // 这两个量既是目标角度的导数，也应送入串级控制器的速度前馈端。
    float yaw_ff_omega;        /**< 限幅后用于前馈和角度积分的 Yaw 角速度（rad/s）。 */
    float pitch_ff_omega;      /**< 限幅后用于前馈和角度积分的 Pitch 角速度（rad/s）。 */

    float yaw_target_angle;    /**< 从同步位置开始积分得到的 Yaw 目标角（rad）。 */
    float pitch_target_angle;  /**< 从同步位置开始积分得到的 Pitch 目标角（rad）。 */
} Struct_Gimbal_Control_Output;

/**
 * @brief 云台自稳控制器的配置与运行状态。
 *
 * 首次使能、模式切换或反馈恢复时应先将目标角同步到当前机械角，避免角度指令突变。
 */
typedef struct
{
    Struct_Gimbal_Config config;          /**< 输入映射、补偿模式、周期和限位配置。 */
    Struct_Gimbal_Control_Output output;  /**< 本周期的角速度分量、前馈和两轴目标角。 */

    // 上电或模式切换后，必须先把目标角同步到当前机械角，避免云台突然回零。
    uint8_t target_synced;                /**< 非零表示目标角已同步，可继续积分更新。 */
} Struct_Gimbal_Stabilization;

/**
 * @brief 初始化云台自稳控制器。
 *
 * 保存输入增益和周期（s），默认采用基础补偿并关闭机械角限位。
 * 首次获得有效的两轴机械角后同步目标。
 * 模式切换时建议显式调用 Gimbal_Stabilization_Sync_Target()。
 */
void Gimbal_Stabilization_Init(Struct_Gimbal_Stabilization *controller,
                               float kx1, float kx2, float ky1, float ky2, float dt);

/**
 * @brief 设置遥控器和鼠标输入死区。
 *
 * 摇杆与鼠标分别使用各自的输入单位，死区对正负两个方向同时生效。
 * 有限值取绝对值，非有限值按零处理。
 */
void Gimbal_Stabilization_Set_Input_Deadband(Struct_Gimbal_Stabilization *controller,
                                             float rc_deadband, float mouse_deadband);

/**
 * @brief 设置最终参考角速度的对称限幅。
 *
 * Yaw 与 Pitch 分别配置，单位为 rad/s。操作量与补偿量相加后再限幅。
 * 上限非正或非有限时关闭对应轴的限幅。
 */
void Gimbal_Stabilization_Set_Rate_Limits(Struct_Gimbal_Stabilization *controller,
                                          float yaw_omega_limit, float pitch_omega_limit);

/**
 * @brief 设置 Yaw 目标机械角范围。
 *
 * 上下限单位为 rad。仅当 enable 非零、两个边界均为有限数且下限小于上限时才启用限位。
 *
 * @note 启用前必须确认当前目标角位于 [min_angle, max_angle] 内。
 */
void Gimbal_Stabilization_Set_Yaw_Angle_Limit(Struct_Gimbal_Stabilization *controller,
                                              float min_angle, float max_angle, uint8_t enable);

/**
 * @brief 设置 Pitch 目标机械角范围。
 *
 * 上下限单位为 rad。仅当 enable 非零、两个边界均为有限数且下限小于上限时才启用限位。
 *
 * @note 建议实车必须配置；启用前必须确认当前目标角位于 [min_angle, max_angle] 内。
 */
void Gimbal_Stabilization_Set_Pitch_Angle_Limit(Struct_Gimbal_Stabilization *controller,
                                                float min_angle, float max_angle, uint8_t enable);

/**
 * @brief 选择基础 Yaw 补偿或二维视线稳定模式。
 *
 * 两种模式共用 Pitch 补偿，视线稳定模式还将底盘水平角速度耦合到 Yaw 补偿。
 */
void Gimbal_Stabilization_Set_Mode(Struct_Gimbal_Stabilization *controller,
                                   Enum_Gimbal_Stabilization_Mode mode);

/**
 * @brief 将目标角同步到当前机械角，并清除所有瞬时角速度输出。
 *
 * 同步成功后设置目标有效标志，首次使能、重新标零或切换模式时可调用。
 */
void Gimbal_Stabilization_Sync_Target(Struct_Gimbal_Stabilization *controller,
                                      const Struct_Gimbal_Motor_State *motor_state);

/**
 * @brief 标记目标角失效，并清除当前周期的所有角速度输出。
 *
 * 保留原目标角数值并清除同步标志，下次更新将以有效的机械角重新建立目标。
 */
void Gimbal_Stabilization_Invalidate_Target(Struct_Gimbal_Stabilization *controller);

/**
 * @brief 将摇杆和鼠标输入换算为两轴目标角速度。
 *
 * 分别应用死区与增益，将横向输入合成为 Yaw 指令，纵向输入合成后取反作为 Pitch 指令。
 */
void Calculate_Gimbal_Target_Omega(Struct_Gimbal_Stabilization *controller,
                                   const Struct_Gimbal_RC_Input *rc_input);

/**
 * @brief 根据底盘陀螺仪反馈计算两轴补偿角速度。
 *
 * 根据当前关节角投影底盘角速度（rad/s）。基础模式仅抵消底盘的 Z 轴转动和 Pitch 方向分量。
 */
void Calculate_Gimbal_Compensation_Omega(Struct_Gimbal_Stabilization *controller,
                                         const Struct_IMU_Data *chassis_imu,
                                         const Struct_Gimbal_Motor_State *motor_state);

/**
 * @brief 合成最终参考角速度，并积分得到电机目标角度。
 *
 * 限幅后的角速度同时用作前馈与积分输入。目标未同步或周期无效时清零前馈并暂停积分。
 */
void Calculate_Gimbal_Final_Control_Command(Struct_Gimbal_Stabilization *controller);

/**
 * @brief 执行一次完整的云台自稳控制更新。
 *
 * 依次同步机械角、处理操作输入、计算底盘补偿并积分更新目标角。
 * 本周期时长无效时沿用原周期，机械角无效时撤销同步并返回零。
 *
 * @param controller 自稳控制器。
 * @param rc_input 本周期摇杆与鼠标输入，空指针表示无操作输入。
 * @param chassis_imu 底盘角速度反馈，空指针时不叠加底盘补偿。
 * @param motor_state 当前两轴机械角反馈。
 * @param dt_this_cycle 本周期实际时长，单位 s；传入有效正数时会更新 controller->config.dt
 * @return 目标已同步时返回 1，控制器或机械角反馈无效时返回 0。
 */
uint8_t Gimbal_Stabilization_Update(Struct_Gimbal_Stabilization *controller,
                                    const Struct_Gimbal_RC_Input *rc_input,
                                    const Struct_IMU_Data *chassis_imu,
                                    const Struct_Gimbal_Motor_State *motor_state,
                                    float dt_this_cycle);

#endif // GIMBAL_ALG_GIMBAL_STABILIZATION_H
