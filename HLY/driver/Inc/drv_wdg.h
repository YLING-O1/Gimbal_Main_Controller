/**
 * @file drv_wdg.h
 * @brief 独立看门狗句柄与喂狗操作接口。
 * @author YLING
 * @date 2026/11/11
 *
 * 使用 CubeMX 的 hiwdg 句柄；由主任务在健康检查通过后刷新。
 * 供主循环或任务在正常运行时调用，以维持独立看门狗计数。
 */

#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_DRV_WDG_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_DRV_WDG_H

#include "iwdg.h"


void IWDG_Independent_Feed(void);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_DRV_WDG_H
