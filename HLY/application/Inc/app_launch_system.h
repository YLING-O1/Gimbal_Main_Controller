/**
 * @file app_launch_system.h
 * @brief 发射机构卡弹及热量停机请求接口。
 * @author YLING
 * @date 2026/11/12
 *
 * 采样端通过应用接口上报负载和热量，主循环每毫秒读取停机原因。
 * 两种采样各自计时，故障原因会锁存，故障解除后由人工复位。
 */

#ifndef GIMBAL_G4_APP_LAUNCH_SYSTEM_H
#define GIMBAL_G4_APP_LAUNCH_SYSTEM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 停机原因可同时出现。INPUT_INVALID 表示数据缺失、过期或无效。 */
enum
{
    APP_LAUNCH_STOP_NONE          = 0U,
    APP_LAUNCH_STOP_JAM           = 1U << 0,
    APP_LAUNCH_STOP_HEAT          = 1U << 1,
    APP_LAUNCH_STOP_INPUT_INVALID = 1U << 2
};

/**
 * @brief 采样端每收到一份新负载反馈调用一次，可在接收中断中调用。
 * @param raw_current 电调反馈的有符号原始转矩电流值。
 * @param advancing 采样时机构是否正在正向推进。
 * @param valid_for_ms 本次采样的有效毫秒数，传 0 立即标记失效。
 */
void App_LaunchSystem_ReportLoad(int16_t raw_current, bool advancing, uint32_t valid_for_ms);

/**
 * @brief 采样端每取得一份新热量读数或估算值调用一次，可在接收中断中调用。
 * @param heat 当前热量，与 limit 使用同一单位。
 * @param limit 当前热量上限，必须大于零。
 * @param valid_for_ms 本次采样的有效毫秒数，传 0 立即标记失效。
 */
void App_LaunchSystem_ReportHeat(float heat, float limit, uint32_t valid_for_ms);

/**
 * @brief 主循环每 1 ms 调用一次，返回锁存的停机原因位掩码，非零表示请求停机。
 * @param reset_pressed 人工复位键电平；故障解除后重新按下才清除锁存。
 * @note 内部初始化并更新诊断算法，停机执行由上层负责。
 */
uint8_t App_LaunchSystem_UpdateStop(bool reset_pressed);

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_G4_APP_LAUNCH_SYSTEM_H */
