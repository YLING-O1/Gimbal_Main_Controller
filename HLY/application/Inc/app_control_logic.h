/**
 * @file app_control_logic.h
 * @brief 遥控器、键鼠与视觉反馈参与的整车控制策略接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 复用 app_control_types 中的输入、系统状态和执行目标类型，声明状态初始化与策略更新接口。
 * 策略更新内部已调用键鼠策略，供上层按控制周期统一调度。
 */

#ifndef GIMBAL_ALG_CONTROL_LOGIC_H
#define GIMBAL_ALG_CONTROL_LOGIC_H

#include <stdint.h>
#include <stddef.h>

#include "drv_math.h"

// 宏定义最大角速度，映射鼠标移动参数
#define W_MAX (4.0f * PI)
#define K_ANGLE 0.05f // 位控模式下的操作手键盘灵敏度系数
#define DT 0.001f     // 控制周期 1ms

#include "app_control_types.h"

/**
 * @brief 初始化整车控制状态。
 *
 * 默认关闭主控，选择普通功率、装甲板自瞄和云台速度模式，并复位转向与能量机关计时。
 */
void System_State_Init(Struct_System_State* sys_state);
/**
 * @brief 根据遥控器、键鼠和视觉反馈更新整车控制目标。
 *
 * 每个控制周期调用一次，内部已执行键盘策略。遥控离线、输入缺失或主控开关无效时进入失能状态。
 */
void System_Strategy_Update(const Struct_Remote_Data* remote,
                            const Struct_Keyboard_Data* keyboard,
                            const Struct_Mouse_Data* mouse,
                            const Struct_Vision_Data* vision,
                            Struct_System_State* sys_state,
                            Struct_Chassis_Target* chassis_target,
                            Struct_Shooter_Target* shooter_target,
                            Struct_Gimbal_Target* gimbal_target);

#endif //GIMBAL_ALG_CONTROL_LOGIC_H
