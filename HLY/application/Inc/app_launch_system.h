/**
 * @file app_launch_system.h
 * @brief
 * @author YLING
 * @date 2026/11/12
 *
 */

#ifndef GIMBAL_G4_APP_LAUNCH_SYSTEM_H
#define GIMBAL_G4_APP_LAUNCH_SYSTEM_H

#include "alg_clear_malfunction.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ammo_num_per_round 12

extern Struct_Clear_Malfunction_Config clear_malfunction_config;
extern Struct_Clear_Malfunction clear_malfunction;


void App_Launch_System_Init(void);
void App_Feeding_Disc_Set_Motor(float target_omega);
void App_Launch_System_Callback(void);
void App_Launch_System_Update_Referee(float now_heat, float heat_limit, float heat_cd);
void App_Launch_System_Set_Referee_Trusted(uint8_t trusted);

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_G4_APP_LAUNCH_SYSTEM_H */
