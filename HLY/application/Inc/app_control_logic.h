/**
 * @file app_control_logic.h
 * @brief 遥控器、键鼠与视觉反馈参与的整车控制策略接口。
 * @author YLING
 * @date 2026/11/11
 *
 * 定义主控制模式、云台模式、功率模式、目标属性以及输入和输出结构。
 * 声明系统状态初始化与控制策略更新接口，供上层控制循环调用。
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

// 整车每周期调用一次；内部已执行键鼠策略。
void System_State_Init(Struct_System_State* sys_state);
void System_Strategy_Update(const Struct_Remote_Data* remote,
                            const Struct_Keyboard_Data* keyboard,
                            const Struct_Mouse_Data* mouse,
                            const Struct_Vision_Data* vision,
                            Struct_System_State* sys_state,
                            Struct_Chassis_Target* chassis_target,
                            Struct_Shooter_Target* shooter_target,
                            Struct_Gimbal_Target* gimbal_target);

#endif //GIMBAL_ALG_CONTROL_LOGIC_H
