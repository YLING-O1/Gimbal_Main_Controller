/**
 * @file app_launch_system.c
 * @brief 接收负载与热量采样，在应用层更新诊断算法并锁存停机原因。
 * @author YLING
 * @date 2026/11/12
 *
 * 接收端记录毫秒时间戳，主循环使用同一份快照检查时效并更新算法。
 * 算法对象由本文件持有，故障恢复且收到人工复位边沿后清除锁存。
 */

#include "app_launch_system.h"

#include "alg_clear_malfunction.h"
#include "alg_heat_control.h"
#include "stm32g4xx_hal.h"
#include <math.h>
#include <stddef.h>

typedef struct
{
    int16_t raw_current;
    bool advancing;
    uint32_t load_time_ms;
    uint32_t load_valid_for_ms;
    float heat;
    float heat_limit;
    uint32_t heat_time_ms;
    uint32_t heat_valid_for_ms;
} StopSamples;

static volatile StopSamples received;

void App_LaunchSystem_ReportLoad(int16_t raw_current, bool advancing, uint32_t valid_for_ms)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    received.raw_current = raw_current;
    received.advancing = advancing;
    received.load_time_ms = HAL_GetTick();
    received.load_valid_for_ms = valid_for_ms;
    __set_PRIMASK(mask);
}

void App_LaunchSystem_ReportHeat(float heat, float limit, uint32_t valid_for_ms)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    received.heat = heat;
    received.heat_limit = limit;
    received.heat_time_ms = HAL_GetTick();
    received.heat_valid_for_ms = valid_for_ms;
    __set_PRIMASK(mask);
}

static StopSamples ReadStopSamples(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = HAL_GetTick();
    /* 到期后保持失效，直到该来源再次上报。无符号差值允许毫秒计数回绕。 */
    if (now - received.load_time_ms >= received.load_valid_for_ms)
        received.load_valid_for_ms = 0U;
    if (now - received.heat_time_ms >= received.heat_valid_for_ms)
        received.heat_valid_for_ms = 0U;
    StopSamples samples = received;
    __set_PRIMASK(mask);
    return samples;
}

uint8_t App_LaunchSystem_UpdateStop(bool reset_pressed)
{
    static Struct_Clear_Malfunction jam;
    static Struct_Heat_Control heat;
    static uint8_t latched_reasons;
    static bool previous_reset_pressed;
    StopSamples samples = ReadStopSamples();
    uint8_t reasons = APP_LAUNCH_STOP_NONE;

    if (!jam.Initialized) Clear_Malfunction_Init(&jam, NULL);
    if (!heat.Initialized) Heat_Control_Init(&heat, NULL);

    if (!jam.Initialized || samples.load_valid_for_ms == 0U)
    {
        /* 反馈中断不能计入连续卡弹确认时间。历史停机原因由应用层保留。 */
        Clear_Malfunction_Reset(&jam);
        reasons |= APP_LAUNCH_STOP_INPUT_INVALID;
    }
    else
    {
        /* 停机检测只取状态，算法的位置输入固定为零。 */
        Clear_Malfunction_TIM_1ms_Update(&jam, samples.raw_current, 0.0f, samples.advancing, 1U);
        if (Clear_Malfunction_Should_Reverse(&jam)) reasons |= APP_LAUNCH_STOP_JAM;
    }

    if (!heat.Initialized || samples.heat_valid_for_ms == 0U ||
        !isfinite(samples.heat) || samples.heat < 0.0f ||
        !isfinite(samples.heat_limit) || samples.heat_limit <= 0.0f)
    {
        reasons |= APP_LAUNCH_STOP_INPUT_INVALID;
    }
    else
    {
        /* 最新热量由采样端提供，保护层不推算两次上报之间的冷却量。 */
        Heat_Control_TIM_1ms_Update(&heat, 0.0f, samples.heat, samples.heat_limit, 0.0f);
        if (heat.Now_Heat >= heat.Heat_Limit_Max || heat.Heat_Margin < heat.Config.Ceasefire_Margin)
            reasons |= APP_LAUNCH_STOP_HEAT;
    }

    latched_reasons |= reasons;
    bool jam_cleared = !(latched_reasons & APP_LAUNCH_STOP_JAM) ||
                       fabsf((float)samples.raw_current) <= jam.Config.Current_Low;
    if (reset_pressed && !previous_reset_pressed && reasons == APP_LAUNCH_STOP_NONE &&
        jam.Status == Clear_Malfunction_NORMAL && jam_cleared)
    {
        latched_reasons = APP_LAUNCH_STOP_NONE;
    }
    previous_reset_pressed = reset_pressed;
    return latched_reasons;
}
