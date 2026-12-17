//
// Created by YLING on 2026/12/14.
//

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
Enum_Remote_Control_State SD_State = GIMBAL_MANUAL;

HAL_StatusTypeDef crsf_init_status = HAL_ERROR;

/* 辅助：将 ch4 / ch3（1000~2000）换算成相对中位 1500 的摇杆输入写入 rc_input，供自稳模式使用 */
static void App_Remote_Update_Gimbal_RC_Input(void)
{
    if (CRSF_IsFailsafe() || (ch3 < RC_CH_VALID_MIN_US) || (ch3 > RC_CH_VALID_MAX_US) ||
        (ch4 < RC_CH_VALID_MIN_US) || (ch4 > RC_CH_VALID_MAX_US))
    {
        rc_input.rc_rx   = 0.0f;
        rc_input.rc_ry   = 0.0f;
        rc_input.mouse_x = 0.0f;
        rc_input.mouse_y = 0.0f;
    }
    else
    {
        /* 死区由 Gimbal_Stabilization_Set_Input_Deadband(10.0f, 0.0f) 内部处理 */
        rc_input.rc_rx   = (float)((int32_t)ch4 - (int32_t)RC_CH_MID_US); /* 只接 ch4 控 Yaw（-500 ~ +500） */
        rc_input.rc_ry   = 0.0f;                                          /* ch3 是不回中油门杆，禁止走速度积分 */
        rc_input.mouse_x = 0.0f;
        rc_input.mouse_y = 0.0f;
    }
}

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
        Gimbal_Stabilization_Invalidate_Target(&Gimbal_Stabilizer);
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

    /* 2. 开关解析（建议改成范围判断如 <1250 / 1250~1750 / >1750） */
    switch (ch5)
    {
    case 1000:
        //SA为上：开启遥控
        SA_State = Robot_Enable;
        break;
    case 2000:
        //SA为下：关闭遥控
        SA_State = Robot_Disable;
        break;
    default:
        break;
    }

    switch (ch6)
    {
    case 1000:
        //SB为上：底盘锁死
        SB_State = CHASSIS_LOCK;
        break;
    case 1503:
        //SB为中：底盘跟随
        SB_State = CHASSIS_FOLLOW;
        break;
    case 2000:
        //SB为下：小陀螺
        SB_State = CHASSIS_SPIN;
        break;
    default:
        break;
    }

    switch (ch7)
    {
    case 1000:
        //SC为上：发射机构关闭
        SC_State = SHOOT_STOP;
        break;
    case 1053:
        //SC为中：发射机构预热
        SC_State = SHOOT_READY;
        break;
    case 2000:
        //SC为下：发射机构开启
        SC_State = SHOOT_FIRE;
        break;
    default:
        break;
    }

    switch (ch8)
    {
    case 1000:
        //SD为上：开启遥控
        SD_State = GIMBAL_STABILIZATION;
        break;
    case 2000:
        //SD为下：关闭遥控
        SD_State = GIMBAL_MANUAL;
        break;
    default:
        break;
    }

    /* 3. 总使能开关为关：统一安全停机 */
    if (SA_State != Robot_Enable)
    {
        rc_input = (Struct_Gimbal_RC_Input){0};
        App_Shoot_Stop();
        Gimbal_Stabilization_Invalidate_Target(&Gimbal_Stabilizer);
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
        /* 手动模式：在这里更新 RS05 目标角/目标转速，由 TIM6 里的 RS05 PID 回调闭环下发 */
        App_Gimbal_Manual();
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

