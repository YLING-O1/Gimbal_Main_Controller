/**
 * @file alg_gimbal_compensation.h
 * @brief 云台重力矩与转动阻力前馈补偿的参数及接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 定义简易和一般重力补偿、恒定与二次拟合阻力补偿所需的模型参数。
 * 角度使用 rad、角速度使用 rad/s，输出为模型坐标系下的扭矩，单位 N*m。
 */


#ifndef GIMBAL_ALG_RESISTANCE_AND_GRAVITY_COMPENSATION_H
#define GIMBAL_ALG_RESISTANCE_AND_GRAVITY_COMPENSATION_H

#include "alg_rotation_matrix.h"

// 标准重力加速度，单位 m/s^2
#define GIMBAL_GRAVITY_CONSTANT 9.80665f

/**
 * @note 本模块中的角度统一使用 rad，角速度统一使用 rad/s，长度统一使用 m，质量统一使用 kg，函数输出统一为模型坐标系下的 N*m
 * @note 电机安装方向、减速比、力矩常数等硬件符号应在“模型扭矩 -> 电机指令”的映射层统一处理
 *       不要通过把质量、gravity_k 等物理参数设为负数来修正
 */

/**
 * @brief 底盘水平时的 Pitch 重力补偿参数。
 *
 * 简化模型采用负余弦计算扭矩，安装偏角由 offset_gamma 单独给出。
 */
typedef struct
{
    float gravity_k;      /**< 非负重力矩系数，按质量、重力加速度和力臂的乘积标定（N·m）。 */
    float offset_gamma;   /**< 重心相对枪线的偏移角（rad）。 */
} Struct_Gimbal_Gravity_Simple_Config;

/**
 * @brief 结合底盘姿态计算双轴重力矩的模型参数。
 *
 * 在对应关节的固连坐标系中标定质量与力臂。负载重心偏角已包含在位置向量中，计算时直接使用关节角。
 */
typedef struct
{
    float mass;           /**< 与 Pitch 机构固连的负载总质量（kg），须为非负值。 */

    /*
     * r_P_Y：在P系下，从Pitch负载重心(P原点)指向Y原点/转轴参考点的向量。
     * 该向量必须在“Pitch编码器零位对应的固连坐标系”中标定，因此重心相对
     * 枪线的偏角 gamma 已包含在 xyz 三个分量中；一般重力算法只旋转 beta，
     * 不应再额外把 gamma 加到 Pitch 角上
     */
    float r_P_Y_x;  /**< 从负载重心指向 Y 系原点的向量在 P 系的 X 分量（m）。 */
    float r_P_Y_y;  /**< 从负载重心指向 Y 系原点的向量在 P 系的 Y 分量（m）。 */
    float r_P_Y_z;  /**< 从负载重心指向 Y 系原点的向量在 P 系的 Z 分量（m）。 */

    /*
     * r_Y_C：在Y系下，从Y原点指向C原点的向量。
     * 为使 Z 分量投影等价于 Yaw 电机轴扭矩，C原点必须位于Yaw转轴线上；
     * 常规同轴云台应满足 r_Y_C_x = r_Y_C_y = 0。
     */
    float r_Y_C_x;  /**< 从 Y 系原点指向底盘原点的向量在 Y 系的 X 分量（m）。 */
    float r_Y_C_y;  /**< 从 Y 系原点指向底盘原点的向量在 Y 系的 Y 分量（m）。 */
    float r_Y_C_z;  /**< 从 Y 系原点指向底盘原点的向量在 Y 系的 Z 分量（m）。 */
} Struct_Gimbal_Gravity_General_Config;

/**
 * @brief 带零速过渡的恒幅阻力补偿参数。
 *
 * 低速时补偿幅值随角速度绝对值线性增加，达到阈值后保持恒定，补偿方向随转向变化。
 */
typedef struct
{
    float constant_torque;      /**< 离开过零区后的恒定扭矩幅值（N·m），须为非负值。 */
    float cont_threshold;       /**< 线性过渡段的角速度上界（rad/s），须大于零。 */
} Struct_Gimbal_Resist_Low_Config;

/**
 * @brief 单轴阻力矩的二次拟合参数。
 *
 * 正反转共用幅值曲线，低速段线性过渡，高速段使用限速点的拟合值。
 */
typedef struct
{
    // 阻力幅值拟合：T = a0 + a1*|w| + a2*|w|^2。本模型默认正反转对称。
    float coeff_a0;         /**< 扭矩拟合曲线的常数项（N·m）。 */
    float coeff_a1;         /**< 角速度绝对值的一次项系数。 */
    float coeff_a2;         /**< 角速度平方项系数。 */
    float cont_threshold;       /**< 线性过渡段的角速度上界（rad/s），须大于零。 */
    float limit_threshold;      /**< 拟合使用的角速度上限（rad/s），须高于过渡阈值。 */
    float max_torque;           /**< 最终补偿扭矩的幅值上限（N·m），须大于零。 */
} Struct_Gimbal_Resist_High_Config;

/**
 * @brief 双轴云台模型输出的补偿扭矩。
 *
 * 上层按关节的扭矩电流系数和安装方向换算为电机指令。
 */
typedef struct
{
    float yaw_torque;           /**< 模型坐标系下的 Yaw 轴补偿扭矩（N·m）。 */
    float pitch_torque;         /**< 模型坐标系下的 Pitch 轴补偿扭矩（N·m）。 */
} Struct_Gimbal_Comp_Torque;

/**
 * @brief 计算水平底盘上的 Pitch 重力补偿。
 *
 * 将俯仰角与安装偏角相加后代入余弦模型，返回补偿扭矩（N·m）。参数无效时返回零。
 *
 * @return 模型坐标系补偿扭矩；输入或配置非法时返回0
 */
float Calculate_Gimbal_Simple_Gravity_Comp(float pitch_angle,
                                           const Struct_Gimbal_Gravity_Simple_Config* config);

/**
 * @brief 根据底盘姿态与关节角计算双轴重力补偿。
 *
 * 将重力投影到两轴坐标系，结合质量及力臂求取 Yaw 和 Pitch 补偿扭矩（N·m）。
 *
 * @note 该函数仅补偿重力，不是完整的加速度/惯性补偿。完整加速度补偿还需要
 *       加速度计比力、IMU安装位置、角速度、角加速度和负载惯量等参数。
 * @note 输入或配置非法时输出清零。
 */
void Calculate_Gimbal_General_Gravity_Comp(const Struct_IMU_Data* chassis_imu,
                                           const Struct_Gimbal_Encoder_Data* encoder,
                                           const Struct_Gimbal_Gravity_General_Config* config,
                                           Struct_Gimbal_Comp_Torque* output_torque);

/**
 * @brief 计算带零速过渡的恒幅阻力补偿。
 *
 * 在连续化阈值内按角速度线性增大扭矩幅值，超过阈值后保持配置的恒定幅值。
 *
 * @note target_omega可传目标角速度；若希望按真实摩擦状态补偿，也可由调用者传入低通滤波后的实际角速度。
 */
float Calculate_Gimbal_Axis_Resist_Low(float target_omega,
                                       const Struct_Gimbal_Resist_Low_Config* config);

/**
 * @brief 按二次拟合曲线计算单轴阻力补偿。
 *
 * 低速段从零线性过渡，高速段取限速点的拟合值。输出限幅后按转向赋予符号。
 */
float Calculate_Gimbal_Axis_Resist_High(float target_omega,
                                        const Struct_Gimbal_Resist_High_Config* config);

#endif // GIMBAL_ALG_RESISTANCE_AND_GRAVITY_COMPENSATION_H
