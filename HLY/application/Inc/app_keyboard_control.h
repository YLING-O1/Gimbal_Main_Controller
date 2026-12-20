/**
 * @file app_keyboard_control.h
 * @brief 键盘功能状态切换与底盘、发射机构目标更新接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 复用 app_control_types 中的键盘输入、系统状态及目标类型，声明初始化和策略更新入口。
 * 使用 System_Strategy_Update 时无需重复调用键盘策略，独立调用时须先设置有效主控模式。
 */

#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_APP_KEYBOARD_CONTROL_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_APP_KEYBOARD_CONTROL_H

#include "app_control_types.h"

/**
 * @brief 初始化键盘策略使用的系统状态。
 *
 * 调用 System_State_Init 统一设置默认值，独立使用键盘策略前需由上层选定有效主控模式。
 */
void Keyboard_System_State_Init(Struct_System_State* sys_state);
/**
 * @brief 根据按键状态更新底盘运动目标和发射参数。
 *
 * 处理组合键、功率模式与自瞄模式切换，按 1 ms 周期维护能量机关计时。
 * 整车策略已调用本接口，同一周期无需重复处理按键。
 */
void Keyboard_Strategy_Update(const Struct_Keyboard_Data* keyboard,
                              Struct_System_State* sys_state,
                              Struct_Chassis_Target* chassis_target,
                              Struct_Shooter_Target* shooter_target);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_APP_KEYBOARD_CONTROL_H
