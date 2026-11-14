/**
 * @file drv_pwm.c
 * @brief 通过 Timer C 的比较单元 1 调节 PB12 波形。
 * @author YLING
 * @date 2026/11/13
 *
 * 使用周期置位、比较复位和重复事件装载；关闭时直接禁止 TC1 输出。
 * 占空比按实际周期换算，调用者独占该通道。
 */
#include "drv_pwm.h"
#include "hrtim.h"

#include <stdbool.h>

static bool ready;

void Drv_PWM_Stop(void)
{
    if (hhrtim1.Instance == HRTIM1 && __HAL_RCC_HRTIM1_IS_CLK_ENABLED()) {
        hhrtim1.Instance->sCommonRegs.ODISR = HRTIM_OUTPUT_TC1;
    }
}

HAL_StatusTypeDef Drv_PWM_Init(void)
{
    ready = false;
    Drv_PWM_Stop();
    if (hhrtim1.Instance != HRTIM1 || !__HAL_RCC_HRTIM1_IS_CLK_ENABLED() ||
        hhrtim1.State != HAL_HRTIM_STATE_READY) {
        return HAL_ERROR;
    }

    __HAL_HRTIM_SETCOMPARE(&hhrtim1, HRTIM_TIMERINDEX_TIMER_C, HRTIM_COMPAREUNIT_1, 0U);
    HAL_StatusTypeDef status = HAL_HRTIM_SoftwareUpdate(&hhrtim1, HRTIM_TIMERUPDATE_C);
    if (status == HAL_OK) {
        status = HAL_HRTIM_WaveformCountStart(&hhrtim1, HRTIM_TIMERID_TIMER_C);
    }
    ready = (status == HAL_OK);
    return status;
}

HAL_StatusTypeDef Drv_PWM_SetDuty(uint16_t duty_permille)
{
    if (!ready || duty_permille > 1000U) {
        Drv_PWM_Stop();
        return HAL_ERROR;
    }
    if (duty_permille == 0U) {
        Drv_PWM_Stop();
        return HAL_OK;
    }

    uint32_t period = __HAL_HRTIM_GETPERIOD(&hhrtim1, HRTIM_TIMERINDEX_TIMER_C);
    if (period == 0U || period >= UINT16_MAX) {
        Drv_PWM_Stop();
        return HAL_ERROR;
    }
    /* 100% 时比较值超过周期，不会产生复位事件。 */
    uint32_t compare = duty_permille == 1000U ? period + 1U :
                       (period * duty_permille + 500U) / 1000U;
    __HAL_HRTIM_SETCOMPARE(&hhrtim1, HRTIM_TIMERINDEX_TIMER_C, HRTIM_COMPAREUNIT_1, compare);

    if ((hhrtim1.Instance->sCommonRegs.OENR & HRTIM_OUTPUT_TC1) != 0U) {
        return HAL_OK; /* 运行中在下一个周期边界装载新值。 */
    }
    HAL_StatusTypeDef status = HAL_HRTIM_SoftwareUpdate(&hhrtim1, HRTIM_TIMERUPDATE_C);
    if (status == HAL_OK) {
        status = HAL_HRTIM_WaveformOutputStart(&hhrtim1, HRTIM_OUTPUT_TC1);
    }
    return status;
}
