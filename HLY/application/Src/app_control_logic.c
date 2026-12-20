/**
 * @file app_control_logic.c
 * @brief 整车控制模式切换与底盘、云台目标指令生成实现。
 * @author YLING
 * @date 2026/12/20
 *
 * 结合遥控器、键鼠和视觉反馈更新系统控制状态及目标。
 * 在策略更新中处理输入设备选择、模式切换和离线状态。
 */

#include "app_control_logic.h"
#include "app_keyboard_control.h"
#include <math.h>

/**
 * @brief 初始化整车控制状态。
 *
 * 默认关闭主控，选择普通功率、装甲板自瞄和云台速度模式，并复位转向与能量机关计时。
 */
void System_State_Init(Struct_System_State* sys_state)
{
    if (sys_state == NULL) return;

    sys_state->main_control_mode = Main_Control_DISABLE;
    sys_state->power_mode = Power_Mode_NORMAL;
    sys_state->auto_aim_mode = Auto_Aim_ARMOR;
    sys_state->rune_state_timer = 0;

    // 云台相关初始化
    sys_state->gimbal_mode = Gimbal_Mode_SPEED;
    sys_state->gimbal_control_src = 0;
    sys_state->gimbal_turn_timer = 0;

    // 各系统可信度及默认状态初始化
    sys_state->vision_trusted = 1;       // 视觉可信：默认状态
    sys_state->super_cap_trusted = 1;    // 超级电容可信：默认状态
    sys_state->referee_trusted = 1;      // 裁判系统可信：默认状态
    sys_state->team_color = Team_RED;    // 默认红方
    sys_state->chassis_priority = Priority_HP;
    sys_state->shooter_priority = Priority_COOLING;
    sys_state->operator_level = 1;
}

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
                            Struct_Gimbal_Target* gimbal_target)
{
    if (!sys_state || !chassis_target || !shooter_target || !gimbal_target) return;
    uint8_t was_disabled = sys_state->main_control_mode == Main_Control_DISABLE;
    *gimbal_target = (Struct_Gimbal_Target){0};
    if (!remote || !keyboard || !mouse || remote->is_offline ||
        (remote->left_switch != Switch_MID && remote->left_switch != Switch_UP) ||
        !isfinite(mouse->x) || !isfinite(mouse->y))
    {
        sys_state->main_control_mode = Main_Control_DISABLE;
        sys_state->gimbal_mode = Gimbal_Mode_SPEED;
        sys_state->gimbal_control_src = 0U;
        sys_state->gimbal_turn_timer = 0U;
        *chassis_target = (Struct_Chassis_Target){0};
        return;
    }
    else if (remote->left_switch == Switch_MID)
    {
        sys_state->main_control_mode = Main_Control_OPERATOR;
    }
    else if (remote->left_switch == Switch_UP)
    {
        sys_state->main_control_mode = Main_Control_AUTOAIM;
    }

    // 维持一键调头计时器更新 (假设1kHz调用, dt=1ms)
    if (sys_state->gimbal_turn_timer > 0)
    {
        sys_state->gimbal_turn_timer--;
    }
    gimbal_target->trigger_turn_around = 0; // 单次触发标志位清零

    // ==============================================================
    // 2. 模块与整车控制宏逻辑 (组合键 Ctrl + Shift + 任意键)
    // ==============================================================
    uint8_t is_ctrl_shift_held = (keyboard->Ctrl == KEY_HOLD && keyboard->Shift == KEY_HOLD);

    // 公共按键边沿由键鼠策略消费一次；视觉可信开关属于云台。
    Keyboard_Strategy_Update(keyboard, sys_state, chassis_target, shooter_target);
    if (is_ctrl_shift_held && keyboard->V == KEY_PRESSED) sys_state->vision_trusted = !sys_state->vision_trusted;
    gimbal_target->resync_required = was_disabled;

    // ==============================================================
    // 3. 云台自瞄判断与控制逻辑 (鼠标与G键)
    // ==============================================================
    // 一键调头, G【按下】(非组合键时)
    if (!is_ctrl_shift_held && keyboard->G == KEY_PRESSED)
    {
        gimbal_target->trigger_turn_around = 1;
        sys_state->gimbal_turn_timer = 1500; // 未来 1.5s 内强制为角度控制
    }

    // 判断当前是否开启自瞄逻辑 (右键按住 或 拨码开关在上)
    uint8_t is_auto_aim_active = (mouse->Right_Button == KEY_HOLD) || (sys_state->main_control_mode == Main_Control_AUTOAIM);

    if (is_auto_aim_active)
    {
        // 只要触发自瞄逻辑（无论视觉是否可信），云台均切为角度控制
        sys_state->gimbal_mode = Gimbal_Mode_ANGLE;

        // 视觉可信且识别到目标 -> 视觉控制云台；否则 -> 操作手控制云台
        if (sys_state->vision_trusted && vision && vision->is_target_recognized &&
            isfinite(vision->target_yaw_angle) && isfinite(vision->target_pitch_angle))
        {
            sys_state->gimbal_control_src = 1; // 视觉自瞄控制
        }
        else
        {
            sys_state->gimbal_control_src = 0; // 视觉不可信或丢失目标，保留云台角度环但由操作手控制
        }
    }
    else
    {
        // 常规模式，默认状态
        sys_state->gimbal_mode = Gimbal_Mode_SPEED;
        sys_state->gimbal_control_src = 0; // 云台由操作手控制
    }

    // 一键调头后的 1.5s 内，强制云台为位控（角度控制）
    if (sys_state->gimbal_turn_timer > 0)
    {
        sys_state->gimbal_mode = Gimbal_Mode_ANGLE;
        sys_state->gimbal_control_src = 0; // 此时不可触发自瞄（通常调头是为了跑路）
    }

    // --- 云台目标值结算 ---
    if (sys_state->gimbal_control_src == 0)
    {
        // 操作手控制
        if (sys_state->gimbal_mode == Gimbal_Mode_SPEED)
        {
            // 速控：直接对应键鼠通道值乘上一个系数
            gimbal_target->yaw_v_target = mouse->x * W_MAX;
            gimbal_target->pitch_v_target = mouse->y * W_MAX;

            gimbal_target->yaw_angle_increment = 0;
            gimbal_target->pitch_angle_increment = 0;
        }
        else
        {
            // 位控：通道值 * 系数 * 控制周期，底层需加到上一时刻目标值上
            gimbal_target->yaw_angle_increment = mouse->x * K_ANGLE * DT;
            gimbal_target->pitch_angle_increment = mouse->y * K_ANGLE * DT;

            gimbal_target->yaw_v_target = 0;
            gimbal_target->pitch_v_target = 0;
        }
    }
    else
    {
        // 视觉控制 (一定是位控)
        // 底层逻辑: 接收到视觉数据时刻的当前角度值 + 视觉传来的角度差值
        gimbal_target->absolute_valid = 1U;
        gimbal_target->yaw_angle_absolute = vision->target_yaw_angle;
        gimbal_target->pitch_angle_absolute = vision->target_pitch_angle;
    }

}
