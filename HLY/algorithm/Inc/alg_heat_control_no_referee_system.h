/**
 * @file alg_heat_control_no_referee_system.h
 * @brief 基于摩擦轮反馈的发弹检测与本地热量估算接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 定义发弹检测阈值、确认及复位时间、冷却参数和估算器状态。
 * 按 1 ms 周期输入两侧摩擦轮角速度与 C620 原始电流反馈，角速度单位为 rad/s。
 */

#ifndef GIMBAL_ALG_HEAT_CONTROL_NO_REFEREE_SYSTEM_H
#define GIMBAL_ALG_HEAT_CONTROL_NO_REFEREE_SYSTEM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 基于摩擦轮反馈的发弹检测阶段。
 *
 * 两轮就绪后按电流幅值判断发弹，确认后等待负载回落再开始下一次检测。
 */
typedef enum
{
    Heat_Control_No_Referee_FRICTION_STOPPED = 0,  /**< 摩擦轮未使能或转速尚未满足检测条件。 */
    Heat_Control_No_Referee_READY,                 /**< 两轮已就绪，等待电流达到高阈值。 */
    Heat_Control_No_Referee_SHOOT_SUSPECT,         /**< 疑似发弹，正在累计电流持续时间。 */
    Heat_Control_No_Referee_WAIT_RELEASE           /**< 已确认一次发弹，等待电流回落且满足最短复位时间。 */
} Enum_Heat_Control_No_Referee_Status;

/**
 * @brief 本地热量估算与摩擦轮发弹检测参数。
 *
 * 电流阈值使用 C620 反馈帧的原始转矩电流幅值，检测时取两轮中较大的幅值。
 */
typedef struct
{
    float Ammo_Heat;                /**< 每次确认发弹后增加的热量。 */
    float Heat_Limit_Max;           /**< 本地热量上限，用于手动校准限幅和后备余量计算。 */
    float Heat_CD;                  /**< 外部冷却速率无效时采用的每秒冷却量。 */
    float Friction_Ready_Omega;     /**< 两轮均须达到的角速度幅值（rad/s）。 */
    float Shot_Current_High;        /**< 进入疑似发弹状态的电流阈值。 */
    float Shot_Current_Low;         /**< 取消疑似发弹或允许重新检测的电流回落阈值。 */
    uint32_t Shot_Confirm_Time_ms;  /**< 从疑似发弹到确认所需的持续时间（ms）。 */
    uint32_t Shot_Rearm_Time_ms;    /**< 确认发弹后允许重新检测的最短等待时间（ms）。 */
} Struct_Heat_Control_No_Referee_Config;

/**
 * @brief 本地发弹检测与热量估算状态。
 *
 * 每 1 ms 扣除冷却量，在确认发弹时累加热量和发弹次数，输出单周期发弹标志。
 */
typedef struct
{
    Struct_Heat_Control_No_Referee_Config Config;  /**< 本地热量、冷却能力和发弹检测参数。 */
    Enum_Heat_Control_No_Referee_Status Status;    /**< 当前摩擦轮发弹检测阶段。 */
    uint32_t Timer_ms;                             /**< 当前确认或等待阶段的计时（ms）。 */
    uint32_t Estimated_Shot_Count;                 /**< 复位以来根据摩擦轮反馈估计的发弹总数。 */
    float Estimated_Heat;                          /**< 累计发弹并扣除冷却量后的热量估计值。 */
    uint8_t Shot_Detected_Pulse;                   /**< 仅在确认发弹的当前周期置位。 */
    uint8_t Initialized;                           /**< 非零表示估算器已经初始化。 */
} Struct_Heat_Control_No_Referee;

/**
 * @brief 设置本地热量估算器的默认参数。
 *
 * 设置单发热量、冷却参数、摩擦轮就绪转速、电流阈值及检测时序。
 *
 * @param config 待填写配置，传入 NULL 时直接返回。
 */
void Heat_Control_No_Referee_Default_Config(Struct_Heat_Control_No_Referee_Config *config);

/**
 * @brief 初始化无裁判系统热量估算器。
 *
 * 配置为空时使用默认参数，校验通过后从摩擦轮停转状态开始检测。
 *
 * @param estimator 算法对象。
 * @param config 用户配置；传入 NULL 时使用默认配置。
 * @return 初始化成功返回 1，参数非法返回 0。
 */
uint8_t Heat_Control_No_Referee_Init(Struct_Heat_Control_No_Referee *estimator,
                                     const Struct_Heat_Control_No_Referee_Config *config);

/**
 * @brief 复位无裁判系统发弹检测状态与估算热量。
 *
 * 保留配置，清零检测计时、累计发弹次数、发弹脉冲和估算热量。
 *
 * @param estimator 已初始化算法对象。
 */
void Heat_Control_No_Referee_Reset(Struct_Heat_Control_No_Referee *estimator);

/**
 * @brief 手动写入本地估算热量。
 *
 * 忽略负数和非有限值，超过配置上限的有效输入按上限写入。
 *
 * @param estimator 算法对象。
 * @param estimated_heat 新的估算热量。
 */
void Heat_Control_No_Referee_Set_Estimated_Heat(Struct_Heat_Control_No_Referee *estimator, float estimated_heat);

/**
 * @brief 更新冷却计算和摩擦轮电流发弹检测状态机。
 *
 * 每 1 ms 先扣除冷却量，再用两轮中较大的电流幅值判断发弹。
 * 确认后仅置位一拍发弹脉冲，等待电流回落并满足复位时长后再检测。
 *
 * @param estimator 算法对象。
 * @param left_omega 左摩擦轮当前输出轴角速度，单位 rad/s。
 * @param right_omega 右摩擦轮当前输出轴角速度，单位 rad/s。
 * @param left_current 左 M3508/C620 原始转矩电流反馈。
 * @param right_current 右 M3508/C620 原始转矩电流反馈。
 * @param friction_enabled 非零表示摩擦轮已使能。
 * @param cooling_rate 当前采用的每秒冷却值；非法时使用配置后备值。
 */
void Heat_Control_No_Referee_TIM_1ms_Update(Struct_Heat_Control_No_Referee *estimator, float left_omega,
                                            float right_omega, float left_current, float right_current,
                                            uint8_t friction_enabled, float cooling_rate);

/**
 * @brief 获取当前本地估算热量。
 *
 * 读取最近一次更新或校准后的热量，空指针或未初始化时返回零。
 *
 * @param estimator 算法对象。
 * @return 估算热量；对象无效时返回 0。
 */
float Heat_Control_No_Referee_Get_Estimated_Heat(const Struct_Heat_Control_No_Referee *estimator);

#ifdef __cplusplus
}
#endif

#endif // GIMBAL_ALG_HEAT_CONTROL_NO_REFEREE_SYSTEM_H
