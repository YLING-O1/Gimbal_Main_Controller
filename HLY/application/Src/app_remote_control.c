/**
 * @file app_remote_control.c
 * @brief 轮询 CRSF 接收机并根据通道数据更新整车控制请求。
 * @author YLING
 * @date 2026/12/20
 *
 * 根据 CH5 至 CH8 选择使能状态、底盘模式、发射状态和云台模式，收到新通道帧时按需转发给底盘。
 * 遥控失控或整车失能时清空自稳输入，撤销自稳目标同步并请求停射。
 */

#include "app_remote_control.h"

#include "app_data_exchange.h"
#include "app_gimbal.h"
#include "app_launch_system.h"
#include "dvc_CRSF.h"
#include "usart.h"

uint16_t ch1 = 0;
uint16_t ch2 = 0;
uint16_t ch3 = 0;
uint16_t ch4 = 0;
uint16_t ch5 = 0;
uint16_t ch6 = 0;
uint16_t ch7 = 0;
uint16_t ch8 = 0;

/* 安全默认初值：千万别让 SA_State 默认为 0（Robot_Enable），否则上电未连遥控就会使能！ */
Enum_Remote_Control_State SA_State = Robot_Disable;
Enum_Remote_Control_State SB_State = CHASSIS_LOCK;
Enum_Remote_Control_State SC_State = SHOOT_STOP;
Enum_Remote_Control_State SD_State = GIMBAL_STABILIZATION;

HAL_StatusTypeDef crsf_init_status = HAL_ERROR;

/**
 * @brief 将 CH4 相对中位的偏移量写入自稳输入。
 *
 * 仅在小陀螺模式（CHASSIS_SPIN）或底盘跟随模式（CHASSIS_FOLLOW）且信号有效时允许左摇杆左右（CH4）控制云台 Yaw 转向，
 * 其余自稳场景（底盘锁定）、失控或 CH4 越界时清空所有分量。
 */
static void App_Remote_Update_Gimbal_RC_Input(void)
{
    if (((SB_State != CHASSIS_SPIN) && (SB_State != CHASSIS_FOLLOW)) ||
        CRSF_IsFailsafe() ||
        (ch4 < RC_CH_VALID_MIN_US) || (ch4 > RC_CH_VALID_MAX_US))
    {
        rc_input.rc_rx   = 0.0f;
        rc_input.rc_ry   = 0.0f;
        rc_input.mouse_x = 0.0f;
        rc_input.mouse_y = 0.0f;
    }
    else
    {
        /* 死区由 Gimbal_Stabilization_Set_Input_Deadband(20.0f, 0.0f) 内部处理 */
        rc_input.rc_rx   = (float)((int32_t)ch4 - (int32_t)RC_CH_MID_US); /* 小陀螺/跟随模式下接 ch4 控 Yaw（-500 ~ +500） */
        rc_input.rc_ry   = 0.0f;                                          /* ch3 是不回中油门杆，禁止走速度积分 */
        rc_input.mouse_x = 0.0f;
        rc_input.mouse_y = 0.0f;
    }
}

/**
 * @brief 轮询 CRSF 并按遥控开关更新整车控制请求。
 *
 * 处理使能、底盘、发射和云台模式，在使能状态下收到新通道帧时向底盘转发。
 * 失控或整车失能时清空自稳输入、请求停射并撤销云台目标同步。
 */
void App_Remote_Control(void)
{
    if (crsf_init_status == HAL_OK)
    {
        CRSF_Process();
    }
    else
    {
        /* 首次启动失败时每轮只重试一次，继续执行其余前台任务。 */
        crsf_init_status = CRSF_Init(&huart2);
    }

    /* 1. 遥控失控保护 */
    if (CRSF_IsFailsafe())
    {
        SA_State = Robot_Disable;
        rc_input = (Struct_Gimbal_RC_Input){0};
        App_Shoot_Stop();
        App_Gimbal_Reset_Stabilization_Target();
        return;
    }
        ch1 = CRSF_GetUs(0);
        ch2 = CRSF_GetUs(1);
        ch3 = CRSF_GetUs(2);
        ch4 = CRSF_GetUs(3);
        ch5 = CRSF_GetUs(4);
        ch6 = CRSF_GetUs(5);
        ch7 = CRSF_GetUs(6);
        ch8 = CRSF_GetUs(7);

    /* 2. 开关解析（区间判断，避免脉宽 ±1~5 us 抖动漏判） */
    /* SA（两段，ch5）：只有明确拨到上档才使能，其余一律失能更安全 */
    if (ch5 < 1250U)
    {
        SA_State = Robot_Enable;
    }
    else
    {
        SA_State = Robot_Disable;
    }

    /* SB（三段，ch6）：上锁死 / 中跟随 / 下小陀螺 */
    if (ch6 < 1250U)
    {
        SB_State = CHASSIS_LOCK;
    }
    else if (ch6 <= 1750U)
    {
        SB_State = CHASSIS_FOLLOW;
    }
    else
    {
        SB_State = CHASSIS_SPIN;
    }

    /* SC（三段，ch7）：上关闭 / 中预热 / 下开火 */
    if (ch7 < 1250U)
    {
        SC_State = SHOOT_STOP;
    }
    else if (ch7 <= 1750U)
    {
        SC_State = SHOOT_READY;
    }
    else
    {
        SC_State = SHOOT_FIRE;
    }

    /* SD（两段，ch8）：上自稳 / 下手动；先用局部变量合成最终状态再单次写入，避免与 TIM6 中断产生竞态 */
    Enum_Remote_Control_State next_sd = SD_State;
    if (ch8 < 1250U)
    {
        next_sd = GIMBAL_STABILIZATION;
    }
    else if (ch8 > 1750U)
    {
        next_sd = GIMBAL_MANUAL;
    }

    /* 底盘处于跟随或小陀螺时，云台强制对地自稳，防止手动模式把云台锁死在底盘上 */
    if ((SB_State == CHASSIS_FOLLOW) || (SB_State == CHASSIS_SPIN))
    {
        next_sd = GIMBAL_STABILIZATION;
    }
    SD_State = next_sd;

    /* 3. 总使能开关为关：统一安全停机，同时继续转发遥控帧让底盘立即收到失能状态 */
    if (SA_State != Robot_Enable)
    {
        rc_input = (Struct_Gimbal_RC_Input){0};
        App_Shoot_Stop();
        App_Gimbal_Reset_Stabilization_Target();
        if (CRSF_HasNewData())
        {
            App_Data_Exchange_Send_Remote();
        }
        return;
    }

    /* 4. 使能状态：底盘、云台、发射三者独立调度 */

    /* 4.1 云台控制（SD 开关） */
    switch (SD_State)
    {
    case GIMBAL_STABILIZATION:
        /* 只更新 rc_input；App_Gimbal_Stabilization(&rc_input, 0.001f) 已在 main.c 的 TIM6 里按 1 ms 执行 */
        App_Remote_Update_Gimbal_RC_Input();
        break;

    case GIMBAL_MANUAL:
        rc_input = (Struct_Gimbal_RC_Input){0};
        /* 归位期间不覆盖归位目标与自稳同步状态，归位结束后再交由手动模式接管 */
        if (!App_Gimbal_Is_Homing())
        {
            /* 手动模式：在这里更新 RS05 目标角/目标转速，由 TIM6 里的 RS05 PID 回调闭环下发 */
            App_Gimbal_Manual();
        }
        break;

    default:
        break;
    }

    /* 4.2 发射机构控制（SC 开关） */
    switch (SC_State)
    {
    case SHOOT_STOP:
        App_Shoot_Stop();
        break;
    case SHOOT_READY:
        App_Shoot_Ready();
        break;
    case SHOOT_FIRE:
        App_Shoot_Fire();
        break;
    default:
        App_Shoot_Stop();
        break;
    }

    /* 4.3 底盘控制（SB 开关，如需要把 ch1~ch8 发给底盘，在这里调用 App_Data_Exchange_Send_Remote()） */
    if (CRSF_HasNewData())
    {
        switch (SB_State)
        {
        case CHASSIS_LOCK:
            App_Data_Exchange_Send_Remote();
            break;
        case CHASSIS_FOLLOW:
            App_Data_Exchange_Send_Remote();
            break;
        case CHASSIS_SPIN:
            App_Data_Exchange_Send_Remote();
            break;
        default:
            break;
        }
    }
}

