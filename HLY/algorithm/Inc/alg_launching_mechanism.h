/**
 * @file alg_launching_mechanism.h
 * @brief 发射机构电机绑定、控制模式与热量及卡弹管理接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 组合卡弹处理、裁判热量控制和本地热量估算模块，支持禁用、停火、单发与连发。
 * 绑定的 M2006、两个 M3508 及其 PID 须先初始化，控制计算周期为 1 ms。
 */

#ifndef GIMBAL_ALG_LAUNCHING_MECHANISM_H
#define GIMBAL_ALG_LAUNCHING_MECHANISM_H

#include <stdint.h>

#include "alg_clear_malfunction.h"
#include "alg_heat_control.h"
#include "alg_heat_control_no_referee_system.h"
#include "drv_math.h"
#include "dvc_DJI_M2006.h"
#include "dvc_DJI_M3508.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 发射机构的请求模式。
 *
 * 单发仅在进入该模式时触发一次，持续请求单发不会在每个控制周期重复触发。
 */
typedef enum
{
    Launching_Control_DISABLE = 0,  /**< 拨弹输出置零，左右摩擦轮目标速度置零。 */
    Launching_Control_CEASEFIRE,    /**< 保持摩擦轮运转，停止连续供弹。 */
    Launching_Control_SINGLE,       /**< 进入该模式时请求拨弹盘推进一个弹位。 */
    Launching_Control_CONTINUOUS    /**< 按热量控制允许的弹频连续供弹。 */
} Enum_Launching_Control_Type;

/**
 * @brief 发射机构使用的卡弹状态别名。
 *
 * 沿用 Enum_Clear_Malfunction_Status 的正常、疑似、确认和反转处理四个阶段。
 */
typedef Enum_Clear_Malfunction_Status Enum_Launching_Jam_Status;
#define Launching_Jam_NORMAL Clear_Malfunction_NORMAL
#define Launching_Jam_SUSPECT Clear_Malfunction_SUSPECT
#define Launching_Jam_CONFIRMED Clear_Malfunction_CONFIRMED
#define Launching_Jam_PROCESSING Clear_Malfunction_PROCESSING

/**
 * @brief 发射机构使用的发弹检测状态别名。
 *
 * 与 Enum_Heat_Control_No_Referee_Status 共用各阶段取值，便于读取本地估算器状态。
 */
typedef Enum_Heat_Control_No_Referee_Status Enum_Launching_Heat_Detect_Status;
#define Launching_Heat_Detect_FRICTION_STOPPED \
    Heat_Control_No_Referee_FRICTION_STOPPED
#define Launching_Heat_Detect_READY Heat_Control_No_Referee_READY
#define Launching_Heat_Detect_SHOOT_SUSPECT \
    Heat_Control_No_Referee_SHOOT_SUSPECT
#define Launching_Heat_Detect_WAIT_RELEASE \
    Heat_Control_No_Referee_WAIT_RELEASE

/**
 * @brief 发射机构当前采用的热量来源。
 *
 * 从热量控制器同步，用于区分裁判数据可用与仅依赖本地估算的情况。
 */
typedef enum
{
    Launching_Heat_Source_ESTIMATOR = 0,  /**< 使用本地估算热量及后备冷却参数。 */
    Launching_Heat_Source_REFEREE         /**< 使用有效的裁判数据，并结合本地估算热量限制弹频。 */
} Enum_Launching_Heat_Source;

/**
 * @brief 发射机构的机械、热量和故障处理参数。
 *
 * 初始化时将相关字段分别传给卡弹处理、裁判热量控制和本地热量估算模块。
 * 拨弹盘与摩擦轮电流阈值对应 M2006 和 M3508 的 Now_Torque 原始反馈值。
 */
typedef struct
{
    /* 机械和弹丸参数 */
    float Ammo_Num_Per_Round;           /**< 拨弹盘旋转一圈经过的弹位数，用于换算角度与角速度。 */
    float Ammo_Heat;                    /**< 每发弹丸产生的热量。 */

    /* 热量控制参数 */
    float Heat_Ceasefire_Margin;        /**< 热量余量低于此值时停止连续供弹。 */
    float Heat_Slowdown_Margin;         /**< 热量余量低于此值时开始限制弹频。 */
    float Single_Fire_Required_Margin;  /**< 接受单发请求所需的最小热量余量。 */
    float Fallback_Heat_Limit;          /**< 裁判数据不可用时采用的热量上限。 */
    float Fallback_Heat_CD;             /**< 裁判数据不可用时采用的每秒冷却量。 */
    uint32_t Referee_Timeout_ms;        /**< 裁判数据超时时间（ms）。 */

    /* M2006/C610 拨弹盘卡弹参数 */
    float Driver_Jam_Current_High;      /**< 拨弹电流达到此幅值时进入疑似卡弹状态。 */
    float Driver_Jam_Current_Low;       /**< 拨弹电流回落至此幅值时取消卡弹确认。 */
    uint32_t Driver_Jam_Confirm_ms;     /**< 确认拨弹过载所需的持续时间（ms）。 */
    uint32_t Driver_Jam_Reverse_ms;     /**< 卡弹后请求反转的持续时间（ms）。 */
    float Driver_Jam_Reverse_Angle;     /**< 每次解卡时拨弹盘后退的角度幅值（rad）。 */
    float Driver_Angle_Tolerance;       /**< 判定单发拨弹动作到位的角度误差上限（rad）。 */

    /* M3508/C620 摩擦轮发弹检测参数 */
    float Friction_Ready_Omega;         /**< 检测发弹所需的两侧摩擦轮最低角速度幅值（rad/s）。 */
    float Friction_Shot_Current_High;   /**< 触发疑似发弹的摩擦轮电流幅值。 */
    float Friction_Shot_Current_Low;    /**< 解除疑似发弹或恢复检测所需的电流回落阈值。 */
    uint32_t Friction_Shot_Confirm_ms;  /**< 摩擦轮负载升高后确认发弹的持续时间（ms）。 */
    uint32_t Friction_Shot_Rearm_ms;    /**< 确认发弹后再次允许检测的最短等待时间（ms）。 */

    /* 左右摩擦轮安装方向，通常一个为 +1、另一个为 -1。 */
    float Friction_Left_Direction;      /**< 左摩擦轮目标转速的方向系数，通常取 +1 或 −1。 */
    float Friction_Right_Direction;     /**< 右摩擦轮目标转速的方向系数，通常与左轮相反。 */
} Struct_Launching_Config;

/**
 * @brief 发射机构使用的裁判热量数据别名。
 *
 * 沿用 Struct_Heat_Control_Referee_Data 的热量、上限、冷却速率与数据有效性字段。
 */
typedef Struct_Heat_Control_Referee_Data Struct_Launching_Referee_Data;

/**
 * @brief 发射机构的电机绑定、控制请求与运行状态。
 *
 * 调用方应先初始化三个电机对象及其 PID，并在控制器使用期间保持对象有效。
 * 每个控制周期更新热量与卡弹模块，再将计算结果同步到机构状态并生成电机目标。
 */
typedef struct
{
    Struct_RM_Motor_M2006 *Motor_Driver;                       /**< 驱动拨弹盘的 M2006 电机对象。 */
    Struct_RM_Motor_M3508 *Motor_Friction_Left;                /**< 驱动左摩擦轮的 M3508 电机对象。 */
    Struct_RM_Motor_M3508 *Motor_Friction_Right;               /**< 驱动右摩擦轮的 M3508 电机对象。 */

    Struct_Launching_Config Config;                            /**< 初始化后保存的发射机构参数。 */
    Struct_Launching_Referee_Data Referee;                     /**< 从热量控制器同步的最新裁判数据副本。 */

    /* 独立算法模块。 */
    Struct_Clear_Malfunction Clear_Malfunction;                /**< 拨弹盘卡弹检测与反转控制对象。 */
    Struct_Heat_Control Referee_Heat_Control;                  /**< 裁判数据选择、热量余量与弹频限制控制器。 */
    Struct_Heat_Control_No_Referee No_Referee_Heat_Estimator;  /**< 根据摩擦轮反馈估计发弹次数与热量的对象。 */

    Enum_Launching_Control_Type Requested_Control_Type;        /**< 当前请求的发射控制模式。 */
    Enum_Launching_Control_Type Last_Requested_Control_Type;   /**< 上一周期的请求模式，用于识别进入单发模式的边沿。 */
    Enum_Launching_Jam_Status Jam_Status;                      /**< 从卡弹处理模块同步的当前阶段。 */
    Enum_Launching_Heat_Detect_Status Heat_Detect_Status;      /**< 从本地估算器同步的发弹检测阶段。 */
    Enum_Launching_Heat_Source Heat_Source;                    /**< 当前热量控制采用的数据来源。 */

    uint32_t Jam_Timer_ms;                                     /**< 卡弹确认或解卡阶段的计时（ms）。 */
    uint32_t Heat_Detect_Timer_ms;                             /**< 发弹确认或等待复位阶段的计时（ms）。 */
    uint32_t Jam_Event_Count;                                  /**< 复位以来累计确认的卡弹次数。 */
    uint32_t Estimated_Shot_Count;                             /**< 通过摩擦轮反馈估计的累计发弹次数。 */

    float Target_Ammo_Shoot_Frequency;                         /**< 上层请求的弹频（发/s）。 */
    float Now_Ammo_Shoot_Frequency;                            /**< 热量控制允许的弹频（发/s），用于换算连续供弹速度。 */
    float Friction_Omega;                                      /**< 叠加左右轮方向系数前的目标角速度幅值（rad/s）。 */

    float Estimated_Heat;                                      /**< 本地估算器给出的热量。 */
    float Now_Heat;                                            /**< 本周期用于计算余量的热量。 */
    float Heat_Limit_Max;                                      /**< 本周期采用的热量上限。 */
    float Heat_CD;                                             /**< 本周期采用的每秒冷却量。 */
    float Heat_Margin;                                         /**< 当前热量上限与已用热量之差。 */

    float Driver_Hold_Angle;                                   /**< 单发完成或反转解卡后要保持的拨弹角（rad）。 */
    float Driver_Jam_Reverse_Target_Angle;                     /**< 卡弹确认时计算的反转目标角（rad）。 */

    uint8_t Driver_Hold_Valid;                                 /**< 非零时可使用已记录的拨弹保持角。 */
    uint8_t Single_Motion_Active;                              /**< 非零表示已接受单发请求且拨弹动作尚未结束。 */
    uint8_t Single_Fire_Accepted_Pulse;                        /**< 仅在接受单发请求的当前周期置位。 */
    uint8_t Shot_Detected_Pulse;                               /**< 仅在摩擦轮反馈确认发弹的当前周期置位。 */
    uint8_t Heat_Limited;                                      /**< 非零表示允许弹频受热量约束。 */
    uint8_t Initialized;                                       /**< 非零表示已完成子模块初始化与电机绑定。 */
} Struct_Launching_Mechanism;

/**
 * @brief 写入算法组合后的默认参数。
 *
 * 合并解卡、热量控制和本地估算的默认配置，补充每圈弹数、角度容差与摩擦轮方向。
 *
 * @param config 待填写的配置结构体，传入 NULL 时函数直接返回。
 * @note 默认阈值为初始参考值，装车前应根据机构实测波形标定。
 */
void Launching_Mechanism_Default_Config(Struct_Launching_Config *config);

/**
 * @brief 绑定电机并初始化三个独立算法模块。
 *
 * 调用前应先初始化拨弹电机和两侧摩擦轮电机。配置为空时采用默认值。
 * 三个子模块均初始化成功后才保存电机指针并复位调度状态。
 *
 * @param launching 保存调度状态与模块配置的发射机构对象。
 * @param driver 拨弹盘 M2006 电机。
 * @param friction_left 左侧 M3508 摩擦轮电机。
 * @param friction_right 右侧 M3508 摩擦轮电机。
 * @param config 传 NULL 时使用 Launching_Mechanism_Default_Config()。
 * @return 1 成功，0 参数非法。
 */
uint8_t Launching_Mechanism_Init(Struct_Launching_Mechanism *launching, Struct_RM_Motor_M2006 *driver,
                                 Struct_RM_Motor_M3508 *friction_left, Struct_RM_Motor_M3508 *friction_right,
                                 const Struct_Launching_Config *config);

/**
 * @brief 复位调度层和三个独立算法模块。
 *
 * 保留电机绑定与配置，清除单发动作、保持角和发弹记录，恢复默认目标值。
 *
 * @param launching 已经初始化的发射机构对象。
 * @note 复位后处于 DISABLE 状态，必须重新设置摩擦轮转速和发射模式。
 */
void Launching_Mechanism_Reset(Struct_Launching_Mechanism *launching);

/**
 * @brief 设置发射控制模式。
 *
 * 记录本周期请求，超过连发枚举上限的值按禁用处理。
 *
 * @param launching 发射机构对象。
 * @param control_type 禁用、停火、单发或连发。
 * @note SINGLE 为边沿触发；下一次单发前需要先切换到其他模式。
 */
void Launching_Mechanism_Set_Control_Type(Struct_Launching_Mechanism *launching,
                                          Enum_Launching_Control_Type control_type);

/**
 * @brief 设置期望弹频。
 *
 * 单位为发/s。负数或非有限值按零处理，实际允许值由热量模块计算。
 *
 * @param launching 发射机构对象。
 * @param frequency_hz 目标弹频，单位为发/s；负值或非法值会被置零。
 */
void Launching_Mechanism_Set_Target_Ammo_Shoot_Frequency(Struct_Launching_Mechanism *launching, float frequency_hz);

/**
 * @brief 设置摩擦轮目标角速度幅值。
 *
 * 单位为 rad/s。仅接受非负有限值，左右轮转向分别由配置中的方向系数决定。
 *
 * @param launching 发射机构对象。
 * @param omega 角速度幅值，单位 rad/s；左右方向由配置项决定。
 */
void Launching_Mechanism_Set_Friction_Omega(Struct_Launching_Mechanism *launching, float omega);

/**
 * @brief 设置裁判热量数据的可信标志。
 *
 * 同步更新机构内的裁判状态副本，热量模块仍会单独检查数据是否超时。
 *
 * @param launching 发射机构对象。
 * @param trusted 非零表示允许使用尚未超时的裁判系统热量数据。
 */
void Launching_Mechanism_Set_Referee_Trusted(Struct_Launching_Mechanism *launching, uint8_t trusted);

/**
 * @brief 把裁判系统热量数据转交热量控制模块。
 *
 * 传入当前热量、热量上限和冷却速率，处理后同步裁判数据副本。
 *
 * @param launching 发射机构对象。
 * @param now_heat 当前枪口热量。
 * @param heat_limit_max 枪口热量上限。
 * @param heat_cd 枪口每秒冷却值。
 * @note 每收到一帧有效数据时调用，本函数会把数据年龄 Age_ms 清零。
 */
void Launching_Mechanism_Update_Referee_Data(Struct_Launching_Mechanism *launching, float now_heat,
                                             float heat_limit_max, float heat_cd);

/**
 * @brief 手动校准无裁判系统热量估算值。
 *
 * 由本地估算器检查并限制输入值，再将校准结果同步到发射机构对象。
 *
 * @param launching 发射机构对象。
 * @param estimated_heat 要写入的估计热量，函数会限制到合法范围。
 * @note 中途重启且没有裁判数据时，建议灌入已知值或偏保守的热量值。
 */
void Launching_Mechanism_Set_Estimated_Heat(Struct_Launching_Mechanism *launching, float estimated_heat);

/**
 * @brief 按 1 ms 周期更新发射机构状态与电机输出。
 *
 * 每 1 ms 依次更新发弹估算、热量限制、单发请求和卡弹状态，再设置电机目标。
 * 禁用时拨弹电机直接输出零，两侧摩擦轮仍执行各自的周期控制。
 *
 * @param launching 发射机构对象。
 */
void Launching_Mechanism_TIM_1ms_Calculate_PeriodElapsedCallback(Struct_Launching_Mechanism *launching);

/**
 * @brief 更新三个发射电机的在线状态。
 *
 * 每 100 ms 比较各电机的反馈计数，供上层判断拨弹电机与两侧摩擦轮是否在线。
 *
 * @param launching 发射机构对象。
 * @note 内部依次调用 M2006 和两个 M3508 的 Alive 回调。
 */
void Launching_Mechanism_TIM_100ms_Alive_PeriodElapsedCallback(Struct_Launching_Mechanism *launching);

/**
 * @brief 获取当前热量。
 *
 * 返回最近一次热量控制采用的热量值，空指针时返回零。
 *
 * @param launching 发射机构对象。
 * @return 当前热量；对象无效时返回 0。
 */
float Launching_Mechanism_Get_Now_Heat(const Struct_Launching_Mechanism *launching);

/**
 * @brief 获取热量限制后的弹频。
 *
 * 单位为发/s。该值来自热量控制结果，实际发弹次数由摩擦轮反馈另行估算。
 *
 * @param launching 发射机构对象。
 * @return 当前允许弹频，单位为发/s；对象无效时返回 0。
 */
float Launching_Mechanism_Get_Now_Ammo_Shoot_Frequency(const Struct_Launching_Mechanism *launching);

/**
 * @brief 获取独立卡弹处理模块的当前状态。
 *
 * 读取最近同步的卡弹状态，机构指针为空时返回正常状态枚举。
 *
 * @param launching 发射机构对象。
 * @return 当前卡弹状态；对象无效时返回 Launching_Jam_NORMAL。
 */
Enum_Launching_Jam_Status Launching_Mechanism_Get_Jam_Status(const Struct_Launching_Mechanism *launching);

#ifdef __cplusplus
}
#endif

#endif //GIMBAL_ALG_LAUNCHING_MECHANISM_H
