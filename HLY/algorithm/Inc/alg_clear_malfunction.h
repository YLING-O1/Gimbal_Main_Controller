/**
 * @file alg_clear_malfunction.h
 * @brief 拨弹盘卡弹检测与反转解卡的数据结构及接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 定义电流阈值、确认时间、反转角度和卡弹状态，供发射控制模块调用。
 * 更新接口按 1 ms 周期调用；电流使用 C610 原始反馈值，角度单位为 rad。
 */

#ifndef GIMBAL_ALG_CLEAR_MALFUNCTION_H
#define GIMBAL_ALG_CLEAR_MALFUNCTION_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 拨弹盘卡弹检测与解卡阶段。
 *
 * 拨弹电流超过高阈值后开始计时，确认卡弹后由上层执行反转，反转计时结束后恢复正常检测。
 */
typedef enum
{
    Clear_Malfunction_NORMAL = 0,  /**< 正常检测，拨弹推进时监测电流幅值。 */
    Clear_Malfunction_SUSPECT,     /**< 疑似卡弹，等待过载持续达到确认时长。 */
    Clear_Malfunction_CONFIRMED,   /**< 已确认卡弹并记录反转目标角。 */
    Clear_Malfunction_PROCESSING   /**< 正在请求反转，等待反转时长结束。 */
} Enum_Clear_Malfunction_Status;

/**
 * @brief 拨弹盘卡弹检测与反转参数。
 *
 * 电流阈值采用 C610 反馈帧中的原始转矩电流幅值。高阈值触发检测，低阈值用于解除疑似卡弹。
 */
typedef struct
{
    float Current_High;        /**< 开始过载确认的电流阈值，须大于低阈值。 */
    float Current_Low;         /**< 取消过载计时的电流阈值，允许取零。 */
    uint32_t Confirm_Time_ms;  /**< 确认卡弹所需的持续时间（ms）。 */
    uint32_t Reverse_Time_ms;  /**< 执行反转解卡的持续时间（ms）。 */
    float Reverse_Angle;       /**< 从卡弹确认位置向后退回的角度幅值（rad）。 */
} Struct_Clear_Malfunction_Config;

/**
 * @brief 拨弹盘卡弹处理状态。
 *
 * 每 1 ms 更新一次。确认卡弹和执行反转期间，上层可读取锁存的反转目标角。
 */
typedef struct
{
    Struct_Clear_Malfunction_Config Config;  /**< 初始化时校验并保存的检测与反转参数。 */
    Enum_Clear_Malfunction_Status Status;    /**< 当前卡弹检测或解卡阶段。 */
    uint32_t Timer_ms;                       /**< 当前阶段的过载确认或反转计时（ms）。 */
    uint32_t Event_Count;                    /**< 复位以来确认卡弹的累计次数，达到上限后保持。 */
    float Reverse_Target_Angle;              /**< 确认卡弹时的拨弹角减去反转角度幅值（rad）。 */
    uint8_t Initialized;                     /**< 非零表示已通过配置检查并完成初始化。 */
} Struct_Clear_Malfunction;

/**
 * @brief 写入卡弹处理算法默认参数。
 *
 * 配置中包含两级电流阈值、确认与反转时长（ms）以及反转角度（rad）。
 *
 * @param config 待填写的配置，传入 NULL 时直接返回
 */
void Clear_Malfunction_Default_Config(Struct_Clear_Malfunction_Config *config);

/**
 * @brief 初始化卡弹处理算法。
 *
 * 未提供配置时使用默认值，校验通过后复制配置并复位检测状态。
 *
 * @param clear_malfunction 算法对象
 * @param config 用户配置；传入 NULL 时使用默认配置
 * @return 初始化成功返回 1，参数非法返回 0
 */
uint8_t Clear_Malfunction_Init(Struct_Clear_Malfunction *clear_malfunction,
                               const Struct_Clear_Malfunction_Config *config);

/**
 * @brief 复位卡弹处理状态机。
 *
 * 保留当前配置，清空计时、事件次数和反转目标角，恢复正常状态。
 *
 * @param clear_malfunction 已初始化的算法对象
 */
void Clear_Malfunction_Reset(Struct_Clear_Malfunction *clear_malfunction);

/**
 * @brief 更新卡弹检测与反转解卡状态机。
 *
 * 每 1 ms 输入拨弹电流与角度，推进时持续过载才确认卡弹。
 * 确认时记录反转目标，停用检测会结束当前解卡过程。
 *
 * @param clear_malfunction 算法对象
 * @param driver_current M2006/C610 当前原始转矩电流反馈
 * @param driver_angle M2006 拨弹盘当前累计角度，单位 rad
 * @param driver_advancing 非零表示拨弹盘当前正在正向供弹
 * @param enabled 非零表示允许进行卡弹检测；为零时复位状态机
 */
void Clear_Malfunction_TIM_1ms_Update(Struct_Clear_Malfunction *clear_malfunction,
                                      float driver_current,
                                      float driver_angle,
                                      uint8_t driver_advancing,
                                      uint8_t enabled);

/**
 * @brief 判断当前是否处于反转解卡阶段。
 *
 * 确认卡弹和执行反转两个阶段均返回真，调用方据此切换拨弹控制目标。
 *
 * @param clear_malfunction 算法对象
 * @return CONFIRMED 或 PROCESSING 状态返回 1，否则返回 0
 */
uint8_t Clear_Malfunction_Should_Reverse(const Struct_Clear_Malfunction *clear_malfunction);

/**
 * @brief 获取反转解卡目标角度。
 *
 * 返回确认卡弹时的角度减去配置的反转角度，单位为 rad。仅在请求反转时使用。
 *
 * @param clear_malfunction 算法对象
 * @return 反转目标角度，单位 rad；对象无效时返回 0
 */
float Clear_Malfunction_Get_Reverse_Target_Angle(const Struct_Clear_Malfunction *clear_malfunction);

#ifdef __cplusplus
}
#endif

#endif // GIMBAL_ALG_CLEAR_MALFUNCTION_H
