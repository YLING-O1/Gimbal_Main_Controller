/**
 * @file app_launch_system.h
 * @brief 发射系统初始化、拨弹控制与裁判热量更新接口。
 * @author YLING
 * @date 2026/12/20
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
#define SHOOT_FRICTION_LEFT_DIR       (-1.0f)   /* 左摩擦轮正向出弹方向（+1 或 -1） */
#define SHOOT_FRICTION_RIGHT_DIR      ( 1.0f)   /* 右摩擦轮正向出弹方向（通常与左侧相反） */
#define SHOOT_FRICTION_TARGET_OMEGA   450.0f    /* 摩擦轮目标角速度（rad/s，无减速箱） */
#define SHOOT_FRICTION_READY_OMEGA    (SHOOT_FRICTION_TARGET_OMEGA * 0.75f)  /* 允许供弹和发弹检测的摩擦轮最低转速 */
#define SHOOT_FRICTION_SLOPE_STEP     0.5f      /* 斜坡单拍增量（rad/s / ms，0.5 对应 500 rad/s²，0->450 约 0.9 s） */

#define SHOOT_FEEDING_DIR             ( 1.0f)   /* 拨弹盘正向供弹方向（+1 或 -1） */
#define SHOOT_REQUEST_FREQ_HZ         2.0f      /* 开火时请求的期望弹频（发/秒），会被热量算法自动限频 */

extern Struct_Clear_Malfunction_Config clear_malfunction_config;
extern Struct_Clear_Malfunction clear_malfunction;

/**
 * @brief 初始化发射请求、摩擦轮斜坡、热量控制和卡弹检测。
 *
 * 上电时关闭发射使能及供弹请求，依次配置裁判热量控制、本地估算器和拨弹解卡状态机。
 */
void App_Launch_System_Init(void);
/**
 * @brief 请求停止发射机构。
 *
 * 清除供弹请求和摩擦轮使能标志，具体的拨弹停转与摩擦轮滑行由周期回调处理。
 */
void App_Shoot_Stop(void);
/**
 * @brief 请求摩擦轮预热。
 *
 * 置位发射使能并清除供弹请求，由周期回调按电机在线状态更新摩擦轮目标。
 */
void App_Shoot_Ready(void);
/**
 * @brief 请求启动摩擦轮并供弹。
 *
 * 置位使能和供弹请求，后续周期回调根据摩擦轮转速、热量余量及卡弹状态决定拨弹目标。
 */
void App_Shoot_Fire(void);
/**
 * @brief 根据解卡状态与供弹速度设置拨弹电机目标。
 *
 * 反转请求优先使用角度模式。正常供弹时按方向系数换算目标角速度（rad/s），无供弹速度时执行停转。
 */
void App_Feeding_Disc_Set_Motor(float target_omega);
/**
 * @brief 按 1 ms 周期更新发射机构目标。
 *
 * 在拨弹电机 PID 计算前更新摩擦轮斜坡和热量估算，依据转速就绪状态与允许弹频换算拨弹速度。
 * 结合电机在线状态与卡弹检测结果选择正常供弹、反转或停转。
 */
void App_Launch_System_Callback(void);
/**
 * @brief 更新裁判系统回传的热量数据。
 *
 * 收到新数据后传入当前热量、热量上限和每秒冷却值，数据合法时由热量模块重新计时。
 */
void App_Launch_System_Update_Referee(float now_heat, float heat_limit, float heat_cd);
/**
 * @brief 设置裁判热量数据的可信标志。
 *
 * 传入零时使用本地估算，非零时仍需通过热量模块的时效与数值检查。
 */
void App_Launch_System_Set_Referee_Trusted(uint8_t trusted);

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_G4_APP_LAUNCH_SYSTEM_H */
