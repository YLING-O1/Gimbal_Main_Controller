/**
 * @file app_keyboard_control.h
 * @brief 键鼠控制输入、功能状态与运动目标生成接口。
 * @author YLING
 * @date 2026/11/11
 *
 * 定义按键、功率、跟随模式、瞄准属性及键鼠输入数据。
 * 声明键鼠状态初始化和策略更新接口，向上层提供控制状态与运动目标。
 */

#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_APP_KEYBOARD_CONTROL_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_APP_KEYBOARD_CONTROL_H

#include "app_control_types.h"

// 独立使用时由调用方设置有效主控模式；使用 System_Strategy_Update 时无需重复调用。
void Keyboard_System_State_Init(Struct_System_State* sys_state);
void Keyboard_Strategy_Update(const Struct_Keyboard_Data* keyboard,
                              Struct_System_State* sys_state,
                              Struct_Chassis_Target* chassis_target,
                              Struct_Shooter_Target* shooter_target);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_APP_KEYBOARD_CONTROL_H
