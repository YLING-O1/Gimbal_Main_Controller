/**
 * @file app_launch_system.h
 * @brief 发射系统初始化、拨弹控制与裁判热量更新接口。
 * @author YLING
 * @date 2026/11/15
 *
 * 声明卡弹处理对象和发射周期回调，供上层调度及裁判数据接收模块调用。
 * 周期回调按 1 ms 调用，拨弹目标角速度单位为 rad/s。
 */

#ifndef GIMBAL_G4_APP_LAUNCH_SYSTEM_H
#define GIMBAL_G4_APP_LAUNCH_SYSTEM_H

#include "alg_clear_malfunction.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ammo_num_per_round            12

/* 摩擦轮与供弹参数（按实车弹速和安装方向标定） */
#define SHOOT_FRICTION_LEFT_DIR       ( 1.0f)   /* 左摩擦轮正向出弹方向（+1 或 -1） */
#define SHOOT_FRICTION_RIGHT_DIR      (-1.0f)   /* 右摩擦轮正向出弹方向（通常与左侧相反） */
#define SHOOT_FRICTION_TARGET_OMEGA   450.0f    /* 摩擦轮目标角速度（rad/s，无减速箱） */
#define SHOOT_FRICTION_READY_OMEGA    (SHOOT_FRICTION_TARGET_OMEGA * 0.75f)  /* 允许供弹和发弹检测的摩擦轮最低转速 */
#define SHOOT_FRICTION_SLOPE_STEP     0.5f      /* 斜坡单拍增量（rad/s / ms，0.5 对应 500 rad/s²，0->450 约 0.9 s） */

#define SHOOT_FEEDING_DIR             ( 1.0f)   /* 拨弹盘正向供弹方向（+1 或 -1） */
#define SHOOT_REQUEST_FREQ_HZ         5.0f      /* 开火时请求的期望弹频（发/秒），会被热量算法自动限频 */

extern Struct_Clear_Malfunction_Config clear_malfunction_config;
extern Struct_Clear_Malfunction clear_malfunction;

void App_Launch_System_Init(void);
void App_Shoot_Stop(void);
void App_Shoot_Ready(void);
void App_Shoot_Fire(void);
void App_Feeding_Disc_Set_Motor(float target_omega);
void App_Launch_System_Callback(void);
void App_Launch_System_Update_Referee(float now_heat, float heat_limit, float heat_cd);
void App_Launch_System_Set_Referee_Trusted(uint8_t trusted);

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_G4_APP_LAUNCH_SYSTEM_H */
