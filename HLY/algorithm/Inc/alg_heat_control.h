/**
 * @file alg_heat_control.h
 * @brief 裁判热量数据管理与允许发射频率计算接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 定义裁判数据可信标志、超时时间、热量余量和后备数据输入。
 * 更新接口按 1 ms 周期调用，目标和允许发射频率单位为发/s。
 */

#ifndef GIMBAL_ALG_HEAT_CONTROL_H
#define GIMBAL_ALG_HEAT_CONTROL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 热量控制采用的数据来源。
 *
 * 裁判数据须同时满足可信、未超时和数值有效三个条件，任一条件不满足时使用后备数据。
 */
typedef enum
{
    Heat_Control_Source_FALLBACK = 0,  /**< 采用后备热量、上限和冷却速率。 */
    Heat_Control_Source_REFEREE        /**< 采用裁判上限和冷却速率，热量取裁判值与本地估算值中的较大者。 */
} Enum_Heat_Control_Source;

/**
 * @brief 裁判热量控制的限频参数。
 *
 * 根据剩余热量空间选择停火、降频或按目标弹频运行，降频余量应高于停火余量。
 */
typedef struct
{
    float Ammo_Heat;              /**< 每发弹丸增加的热量，须大于零。 */
    float Ceasefire_Margin;       /**< 停火余量，剩余热量空间低于此值时允许弹频为零。 */
    float Slowdown_Margin;        /**< 降频余量，剩余热量空间达到此值时允许使用目标弹频。 */
    uint32_t Referee_Timeout_ms;  /**< 裁判热量数据允许的最大年龄（ms）。 */
} Struct_Heat_Control_Config;

/**
 * @brief 最近一次接收的裁判热量数据。
 *
 * 接收有效数据后将年龄清零，可信标志由上层单独维护。
 */
typedef struct
{
    uint8_t Trusted;       /**< 非零表示上层允许使用该数据源。 */
    uint32_t Age_ms;       /**< 距上次有效更新的时间（ms），复位时置为 UINT32_MAX。 */
    float Now_Heat;        /**< 裁判系统报告的当前枪口热量。 */
    float Heat_Limit_Max;  /**< 裁判系统给出的枪口热量上限。 */
    float Heat_CD;         /**< 裁判系统给出的每秒冷却量。 */
} Struct_Heat_Control_Referee_Data;

/**
 * @brief 热量控制器的配置、数据源与限频结果。
 *
 * 每 1 ms 更新数据年龄并选择热量来源，按热量余量与冷却能力计算允许弹频。
 */
typedef struct
{
    Struct_Heat_Control_Config Config;         /**< 单发热量、停火与降频阈值、裁判数据超时配置。 */
    Struct_Heat_Control_Referee_Data Referee;  /**< 最新裁判数据及其可信标志与年龄。 */
    Enum_Heat_Control_Source Source;           /**< 本次计算采用的数据来源。 */
    float Now_Heat;                            /**< 本周期实际用于限频计算的热量。 */
    float Heat_Limit_Max;                      /**< 所选数据源对应的热量上限。 */
    float Heat_CD;                             /**< 所选数据源对应的每秒冷却量。 */
    float Heat_Margin;                         /**< 热量上限减去当前热量，负值表示已超限。 */
    float Target_Frequency;                    /**< 上层请求的目标弹频（发/s）。 */
    float Allowed_Frequency;                   /**< 根据热量余量计算的允许弹频（发/s）。 */
    uint8_t Heat_Limited;                      /**< 非零表示热量限制使允许弹频低于目标弹频。 */
    uint8_t Initialized;                       /**< 非零表示控制器参数已校验并完成初始化。 */
} Struct_Heat_Control;

/**
 * @brief 写入热量控制默认参数。
 *
 * 同时设置单发热量、停火和降频余量，以及裁判数据的超时时间（ms）。
 *
 * @param config 待填写配置，传入 NULL 时直接返回。
 */
void Heat_Control_Default_Config(Struct_Heat_Control_Config *config);

/**
 * @brief 初始化裁判系统热量控制算法。
 *
 * 配置指针为空时采用默认值，校验通过后复位数据源和限频状态。
 *
 * @param heat_control 算法对象。
 * @param config 用户配置；传入 NULL 时使用默认配置。
 * @return 初始化成功返回 1，参数非法返回 0。
 */
uint8_t Heat_Control_Init(Struct_Heat_Control *heat_control, const Struct_Heat_Control_Config *config);

/**
 * @brief 复位热量控制状态。
 *
 * 保留配置，撤销裁判数据的可信标记，清空热量与弹频并切回后备数据源。
 *
 * @param heat_control 已初始化算法对象。
 */
void Heat_Control_Reset(Struct_Heat_Control *heat_control);

/**
 * @brief 设置裁判系统链路可信标志。
 *
 * 非零表示链路可信，数据是否可用还取决于最近一次更新的时间和热量参数。
 *
 * @param heat_control 算法对象。
 * @param trusted 非零表示链路可信，0 表示使用后备热量数据。
 */
void Heat_Control_Set_Referee_Trusted(Struct_Heat_Control *heat_control, uint8_t trusted);

/**
 * @brief 保存最新的裁判热量数据并重置数据年龄。
 *
 * 仅接受非负的当前热量和冷却速率及正的热量上限，无效输入不会刷新计时。
 *
 * @param heat_control 算法对象。
 * @param now_heat 当前枪口热量。
 * @param heat_limit_max 枪口热量上限。
 * @param heat_cd 每秒冷却值。
 */
void Heat_Control_Update_Referee_Data(Struct_Heat_Control *heat_control,
                                      float now_heat,
                                      float heat_limit_max,
                                      float heat_cd);

/**
 * @brief 判断当前裁判系统热量数据是否有效。
 *
 * 链路须可信，数据年龄不得超过超时阈值，热量、上限和冷却速率也须有效。
 *
 * @param heat_control 算法对象。
 * @return 链路可信、数据有效且未超时返回 1，否则返回 0。
 */
uint8_t Heat_Control_Referee_Is_Valid(const Struct_Heat_Control *heat_control);

/**
 * @brief 更新数据源选择并计算热量限制后的允许弹频。
 *
 * 每 1 ms 更新裁判数据年龄，失效时采用后备热量、上限和冷却速率。
 * 根据所选数据计算余量，并记录允许弹频是否低于目标弹频。
 *
 * @param heat_control 算法对象。
 * @param target_frequency 外部请求弹频，单位发/s。
 * @param fallback_heat 无裁判系统估算的当前热量。
 * @param fallback_heat_limit 无裁判系统使用的热量上限。
 * @param fallback_heat_cd 无裁判系统使用的每秒冷却值。
 * @note 有有效裁判数据时优先使用裁判数据，并取其与估算热量的较大值。
 */
void Heat_Control_TIM_1ms_Update(Struct_Heat_Control *heat_control,
                                float target_frequency,
                                float fallback_heat,
                                float fallback_heat_limit,
                                float fallback_heat_cd);

/**
 * @brief 获取热量限制后的允许弹频。
 *
 * 返回上次周期计算的结果，单位为发/s。对象为空或未初始化时返回零。
 *
 * @param heat_control 算法对象。
 * @return 允许弹频，单位发/s；对象无效时返回 0。
 */
float Heat_Control_Get_Allowed_Frequency(const Struct_Heat_Control *heat_control);

#ifdef __cplusplus
}
#endif

#endif // GIMBAL_ALG_HEAT_CONTROL_H
