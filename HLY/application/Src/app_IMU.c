/**
 * @file app_IMU.c
 * @brief 利用 BMI088 内部温度和外部 PWM 电阻实现恒温控制。
 * @author YLING
 * @date 2026/11/15
 *
 * 通过 alg_PID 接口计算加热占空比，默认采用 PI 参数；测温异常时关热并复位控制器。
 * 四只 150 Ω、125 mW 电阻在 5 V 供电下按 50% 最大占空比运行。
 */
#include "app_IMU.h"
#include "alg_PID.h"
#include "drv_pwm.h"
#include "dvc_BMI088.h"

#include <math.h>

enum { SAMPLE_INTERVAL_MS = 1500U, MAX_DUTY_PERMILLE = 500U };
/* 台架起始参数：比例单位为 ‰/℃，积分单位为 ‰/(℃·s)。 */
static const float kp = 80.0f;
static const float ki = 2.0f;
static const float cutoff_margin_c = 1.0f;
static const float min_operating_c = -40.0f;
static const float max_operating_c = 85.0f;

static bool running;
static bool healthy;
static Struct_PID heater_pid;
static uint32_t last_update_ms;

static void suspend_heat(void)
{
    Drv_PWM_Stop();
    PID_Reset(&heater_pid);
}

void App_IMU_Stop(void)
{
    running = false;
    healthy = false;
    suspend_heat();
}

bool App_IMU_Init(float target_c)
{
    App_IMU_Stop();
    if (!isfinite(target_c) || target_c < min_operating_c ||
        target_c > max_operating_c - cutoff_margin_c) {
        return false;
    }
    if (Drv_PWM_Init() != HAL_OK || BMI088_Init() != BMI088_OK) {
        return false;
    }
    /* 加热输出单位为千分比；关闭微分、前馈和死区。 */
    PID_Init(&heater_pid, kp, ki, 0.0f, 0.0f, MAX_DUTY_PERMILLE, MAX_DUTY_PERMILLE,
             SAMPLE_INTERVAL_MS / 1000.0f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             0.0f, 0.0f, 0.0f, PID_D_First_Disable);
    PID_Set_Target(&heater_pid, target_c);
    last_update_ms = HAL_GetTick();
    running = true;
    healthy = true;
    return true;
}

bool App_IMU_Update(void)
{
    if (!running) {
        return false;
    }
    uint32_t now = HAL_GetTick();
    uint32_t elapsed_ms = now - last_update_ms;
    if (elapsed_ms < SAMPLE_INTERVAL_MS) {
        return healthy;
    }
    last_update_ms = now;
    if (elapsed_ms > 2U * SAMPLE_INTERVAL_MS) {
        /* 前台调度中断后先关热并清除积分，下一节拍用新温度恢复。 */
        suspend_heat();
        healthy = false;
        return false;
    }

    float measured_c;
    if (BMI088_ReadTemperature(&measured_c) != BMI088_OK || !isfinite(measured_c) ||
        measured_c < min_operating_c || measured_c > max_operating_c) {
        suspend_heat();
        healthy = false;
        return false;
    }
    if (measured_c >= heater_pid.Target + cutoff_margin_c) {
        suspend_heat();
        healthy = true;
        return true;
    }

    PID_Set_Now(&heater_pid, measured_c);
    heater_pid.D_T = (float)elapsed_ms / 1000.0f;
    /* 用本次温差和上次积分判断加热端是否已饱和，实际占空比由 PID API 计算。 */
    float previous_integral = PID_Get_I_Error(&heater_pid);
    float error = heater_pid.Target - measured_c;
    float duty_before_integration = heater_pid.K_P * error + heater_pid.K_I * previous_integral;
    if (!PID_TIM_Adjust_PeriodElapsedCallback(&heater_pid)) {
        suspend_heat();
        healthy = false;
        return false;
    }

    if ((duty_before_integration >= MAX_DUTY_PERMILLE && error > 0.0f) ||
        (duty_before_integration <= 0.0f && error < 0.0f)) {
        PID_Set_I_Error(&heater_pid, previous_integral);
    }
    float command = fmaxf(0.0f, PID_Get_Out(&heater_pid));
    healthy = Drv_PWM_SetDuty((uint16_t)(command + 0.5f)) == HAL_OK;
    if (!healthy) {
        suspend_heat();
    }
    return healthy;
}
