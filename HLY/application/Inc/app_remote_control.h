//
// Created by YLING on 2026/12/14.
//

#ifndef GIMBAL_MAIN_CONTROLLER_APP_REMOTE_H
#define GIMBAL_MAIN_CONTROLLER_APP_REMOTE_H

#include "stm32g4xx_hal.h"

#define RC_CH_MIN_US                    1000U
#define RC_CH_MID_US                    1500U
#define RC_CH_MAX_US                    2000U
#define RC_CH_VALID_MIN_US              900U
#define RC_CH_VALID_MAX_US              2100U

typedef enum
{
    //SA
    Robot_Enable = 0,
    Robot_Disable,

    //SB
    CHASSIS_LOCK,
    CHASSIS_FOLLOW,
    CHASSIS_SPIN,

    //SC
    SHOOT_STOP,
    SHOOT_READY,
    SHOOT_FIRE,

    //SD
    GIMBAL_STABILIZATION,
    GIMBAL_MANUAL
} Enum_Remote_Control_State;

extern Enum_Remote_Control_State SA_State;
extern Enum_Remote_Control_State SB_State;
extern Enum_Remote_Control_State SC_State;
extern Enum_Remote_Control_State SD_State;

extern HAL_StatusTypeDef crsf_init_status;

void App_Remote_Control(void);

#endif //GIMBAL_MAIN_CONTROLLER_APP_REMOTE_H
