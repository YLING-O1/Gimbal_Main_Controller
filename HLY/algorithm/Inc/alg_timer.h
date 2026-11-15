/**
 * @file alg_timer.h
 * @brief 基于周期调用的软件定时器状态与操作接口。
 * @author YLING
 * @date 2026/11/15
 *
 * 定义计数、延时及复位、等待、触发和超时状态，提供初始化与查询接口。
 * 周期更新函数应每 1 ms 调用一次，此时计数和延时参数的单位为 ms。
 */

#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_TIMER_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_TIMER_H

#include <stdint.h>
#include <stddef.h>

/**
 * @brief 状态枚举
 */
typedef enum
{
    Timer_Status_RESET = 0,
    Timer_Status_WAIT,
    Timer_Status_TRIGGER,
    Timer_Status_TIMEOUT,
} Enum_Timer_Status;

/**
 * @brief 定时器数据结构体
 */
typedef struct
{
    // 时钟计数
    uint32_t Tick;

    // 延迟时间单元数
    uint32_t Delay;

    // 当前状态
    Enum_Timer_Status Now_Status;
} Struct_Timer;

void Init_Timer(Struct_Timer *timer, uint32_t delay);
uint32_t Get_Timer_Tick(Struct_Timer *timer);
Enum_Timer_Status Get_Timer_Now_Status(Struct_Timer *timer);
void Set_Timer_Delay(Struct_Timer *timer, uint32_t delay);
void Timer_TIM_1ms_Calculate_PeriodElapsedCallback(Struct_Timer *timer);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_TIMER_H
