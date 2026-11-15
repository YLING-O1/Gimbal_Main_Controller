/**
 * @file drv_wdg.c
 * @brief 独立看门狗刷新操作实现。
 * @author YLING
 * @date 2026/11/15
 *
 * 通过 HAL 接口刷新 hiwdg 对应的独立看门狗计数器。
 * 喂狗操作应由正常运行的主循环或任务执行，避免在定时中断中无条件刷新。
 */

#include "drv_wdg.h"

/**
 * @brief 喂独立看门狗
 * 注意，看门狗不可以放在TIM中断回调函数中使用
 */
void IWDG_Independent_Feed(void)
{
    HAL_IWDG_Refresh(&hiwdg);
}
