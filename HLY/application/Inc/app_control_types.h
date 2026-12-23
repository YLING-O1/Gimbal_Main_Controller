/**
 * @file app_control_types.h
 * @brief 遥控、键鼠、视觉和执行目标共用的数据类型。
 * @author YLING
 * @date 2026/12/20
 *
 * 两个策略接口共享同一套状态布局；一次性命令只在当前控制周期有效。
 */

#ifndef APP_CONTROL_TYPES_H
#define APP_CONTROL_TYPES_H

#include <stdint.h>
#include <stddef.h>

/**
 * @brief 键盘按键和鼠标按键的状态。
 *
 * 区分按下和松开瞬间与持续状态，供控制策略判断一次性切换和连续操作。
 */
typedef enum
{
    KEY_IDLE = 0,  /**< 按键处于空闲状态。 */
    KEY_PRESSED,   /**< 本周期检测到按下动作。 */
    KEY_HOLD,      /**< 按键保持按下。 */
    KEY_RELEASED   /**< 本周期检测到释放动作。 */
} Enum_Key_State;

/**
 * @brief 遥控器左前拨杆位置。
 *
 * 整车策略用拨杆位置选择失能、操作手控制或自瞄模式。
 */
typedef enum
{
    Switch_DOWN = 0,  /**< 下档，整车失能。 */
    Switch_MID,       /**< 中档，由操作手控制。 */
    Switch_UP         /**< 上档，请求自瞄。 */
} Enum_Switch_State;

/**
 * @brief 整车主控制模式。
 *
 * 由遥控器在线状态和左前拨杆位置决定，云台是否使用视觉目标还取决于目标有效性。
 */
typedef enum
{
    Main_Control_DISABLE = 0,  /**< 整车失能，清空本周期底盘和云台目标。 */
    Main_Control_OPERATOR,     /**< 操作手控制，可通过鼠标右键请求自瞄。 */
    Main_Control_AUTOAIM       /**< 自瞄模式，视觉目标无效时保留操作手角度控制。 */
} Enum_Main_Control_Mode;

/**
 * @brief 云台运动目标的控制方式。
 *
 * 接收方按该模式选择角速度目标或角度目标。
 */
typedef enum
{
    Gimbal_Mode_SPEED = 0,   /**< 使用 Yaw 与 Pitch 的角速度指令。 */
    Gimbal_Mode_ANGLE        /**< 使用操作手角度增量或有效的视觉绝对角。 */
} Enum_Gimbal_Mode;

/**
 * @brief 底盘功率与机动模式。
 *
 * 键盘策略根据模式选择平移与旋转速度上限，当前加速和爆发模式使用相同的速度上限。
 */
typedef enum
{
    Power_Mode_NORMAL = 0,  /**< 常规运行，采用普通速度上限。 */
    Power_Mode_ACCELERATE,  /**< 加速运行，由单独按住 Shift 请求。 */
    Power_Mode_BURST        /**< 爆发运行，由按住 B 请求并优先于加速模式。 */
} Enum_Power_Mode;

/**
 * @brief 视觉自瞄目标类型。
 *
 * 切换目标类型时同步调整底盘跟随方式和连发判定阈值。
 */
typedef enum
{
    Auto_Aim_ARMOR = 0,  /**< 装甲板识别模式，使用常规跟随。 */
    Auto_Aim_RUNE        /**< 能量机关识别模式，关闭跟随并启动模式计时。 */
} Enum_Auto_Aim_Mode;

/**
 * @brief 本方队伍颜色。
 *
 * 手动切换队伍颜色时，键盘策略同时撤销裁判系统可信标志。
 */
typedef enum { Team_RED = 0, /**< 红方。 */ Team_BLUE /**< 蓝方。 */ } Enum_Team_Color;
/**
 * @brief 底盘和发射机构的属性优先级。
 *
 * 底盘在血量和功率之间选择，发射机构在冷却和爆发之间选择。
 */
typedef enum { Priority_HP = 0, /**< 底盘血量优先。 */ Priority_POWER, /**< 底盘功率优先。 */ Priority_COOLING, /**< 发射机构冷却优先。 */ Priority_BURST /**< 发射机构爆发优先。 */ } Enum_Priority;
/**
 * @brief 底盘跟随模式。
 *
 * 键盘策略根据当前自瞄目标类型选择是否跟随。
 */
typedef enum { Follow_Mode_NORMAL = 0, /**< 常规跟随。 */ Follow_Mode_OFF /**< 关闭跟随。 */ } Enum_Follow_Mode;

/**
 * @brief 整车策略使用的键盘按键状态。
 *
 * 同时按住 Ctrl 与 Shift 时进入组合键操作。移动指令读取持续按住状态，属性切换读取按下事件。
 */
typedef struct
{
    Enum_Key_State W;      /**< 按住增加 X 方向速度，组合键切换底盘属性。 */
    Enum_Key_State S;      /**< 按住减小 X 方向速度。 */
    Enum_Key_State A;      /**< 按住增加 Y 方向速度。 */
    Enum_Key_State D;      /**< 按住减小 Y 方向速度。 */
    Enum_Key_State Q;      /**< 按住增加旋转角速度，组合键切换队伍颜色。 */
    Enum_Key_State E;      /**< 按住减小旋转角速度，组合键切换发射机构属性。 */
    Enum_Key_State G;      /**< 非组合键状态下按下时请求云台调头。 */
    Enum_Key_State Shift;  /**< 按住请求加速，与 Ctrl 同时按住时参与组合键。 */
    Enum_Key_State Ctrl;   /**< 与 Shift 配合进入组合键操作。 */
    Enum_Key_State B;      /**< 按住请求爆发功率模式。 */
    Enum_Key_State V;      /**< 按下切换自瞄目标类型，组合键切换视觉可信标志。 */
    Enum_Key_State C;      /**< 组合键切换超级电容可信标志。 */
    Enum_Key_State X;      /**< 组合键恢复裁判系统可信标志。 */
    Enum_Key_State Z;      /**< 预留的组合键复位输入，当前策略未执行复位。 */
    Enum_Key_State R;      /**< 组合键提高操作手设定等级，最高为 3。 */
    Enum_Key_State F;      /**< 组合键降低操作手设定等级，最低为 1。 */
} Struct_Keyboard_Data;

/**
 * @brief 鼠标自瞄请求与归一化运动输入。
 *
 * 控制策略根据云台模式将移动量换算为目标角速度或本周期角度增量。
 */
typedef struct
{
    Enum_Key_State Right_Button;  /**< 鼠标右键状态，持续按住时请求自瞄。 */
    float x;                      /**< 水平移动量，映射到 −1 至 1，控制偏航。 */
    float y;                      /**< 垂直移动量，映射到 −1 至 1，控制俯仰。 */
} Struct_Mouse_Data;

/**
 * @brief 整车策略使用的遥控器模式与连接状态。
 *
 * 遥控器离线或拨杆不在允许的控制档位时，整车策略进入失能模式。
 */
typedef struct
{
    Enum_Switch_State left_switch;  /**< 左前拨杆位置，选择主控制模式。 */
    uint8_t is_offline;             /**< 遥控器离线标志，零表示在线，非零表示离线。 */
} Struct_Remote_Data;

/**
 * @brief 视觉系统返回的识别状态与目标角。
 *
 * 仅当视觉可信、目标已识别且两轴角度均为有限值时，策略才采用视觉绝对角。
 */
typedef struct
{
    uint8_t is_target_recognized;  /**< 非零表示已识别装甲板或能量机关目标。 */
    float target_yaw_angle;        /**< 视觉解算给出的 Yaw 目标角。 */
    float target_pitch_angle;      /**< 视觉解算给出的 Pitch 目标角。 */
} Struct_Vision_Data;

/**
 * @brief 跨控制周期保存的整车模式、计时与设备可信标志。
 *
 * 整车控制策略与键盘策略共同维护该对象，按 1 ms 周期更新时两个计时字段的单位均为 ms。
 */
typedef struct
{
    Enum_Main_Control_Mode main_control_mode;    /**< 由遥控器选择的整车主控制模式。 */
    Enum_Power_Mode        power_mode;           /**< 当前底盘功率与机动模式。 */
    Enum_Auto_Aim_Mode     auto_aim_mode;        /**< 当前识别装甲板或能量机关的模式。 */
    uint32_t               rune_state_timer;     /**< 进入能量机关模式后累计的时间（ms）。 */

    Enum_Gimbal_Mode       gimbal_mode;          /**< 当前云台采用的速度或角度控制模式。 */
    uint8_t                gimbal_control_src;   /**< 云台目标来源，0 为操作手，1 为视觉自瞄。 */
    uint32_t               gimbal_turn_timer;    /**< 一键调头强制角度控制的剩余时间（ms）。 */

    uint8_t                vision_trusted;       /**< 非零时允许采用有效的视觉目标。 */
    uint8_t                super_cap_trusted;    /**< 非零表示信任超级电容模块。 */
    uint8_t                referee_trusted;      /**< 非零表示允许使用裁判系统数据。 */
    Enum_Team_Color        team_color;           /**< 本方队伍颜色。 */
    Enum_Priority          chassis_priority;     /**< 底盘血量或功率优先设置。 */
    Enum_Priority          shooter_priority;     /**< 发射机构冷却或爆发优先设置。 */
    uint8_t                operator_level;       /**< 操作手手动设定的等级，范围为 1 至 3。 */
} Struct_System_State;

/**
 * @brief 底盘平移、旋转与跟随指令。
 *
 * 键盘策略每周期按功率模式选择速度上限，再根据按键方向生成目标值。
 */
typedef struct
{
    float            vx;           /**< 底盘 X 方向目标速度，W 为正、S 为负。 */
    float            vy;           /**< 底盘 Y 方向目标速度，A 为正、D 为负。 */
    float            omega;        /**< 底盘目标角速度（rad/s），Q 为正、E 为负。 */
    Enum_Follow_Mode follow_mode;  /**< 底盘跟随使能方式，由自瞄目标模式决定。 */
} Struct_Chassis_Target;

/**
 * @brief 发射机构与键盘策略共用的连发阈值和判定结果。
 *
 * 策略设置连发阈值并读取外部超限标志，能量机关模式下超限会切回装甲板模式。
 */
typedef struct
{
    uint8_t is_firing_exceed_threshold;  /**< 外部提供的连发超限标志，非零表示已超过阈值。 */
    float continuous_firing_threshold;   /**< 连发判定阈值，装甲板模式取 0.15，能量机关模式取 1.0。 */
} Struct_Shooter_Target;

/**
 * @brief 云台速度、角度与单周期控制请求。
 *
 * 每次策略更新先清空该对象。接收方应根据控制模式和有效标志选择目标，调头和重新同步请求只处理一次。
 */
typedef struct
{
    float yaw_v_target;           /**< 速度模式下的 Yaw 目标角速度（rad/s）。 */
    float pitch_v_target;         /**< 速度模式下的 Pitch 目标角速度（rad/s）。 */
    float yaw_angle_increment;    /**< 操作手角度模式下本周期应累加的 Yaw 角增量（rad）。 */
    float pitch_angle_increment;  /**< 操作手角度模式下本周期应累加的 Pitch 角增量（rad）。 */
    float yaw_angle_absolute;     /**< 本周期采用的视觉 Yaw 绝对目标角。 */
    float pitch_angle_absolute;   /**< 本周期采用的视觉 Pitch 绝对目标角。 */
    uint8_t trigger_turn_around;  /**< 一次性调头请求，由接收方将相对底盘的偏航目标增加 π rad。 */
    uint8_t absolute_valid;       /**< 非零时本周期的两轴视觉绝对角有效。 */
    uint8_t resync_required;      /**< 从失能恢复时置位，提示接收方按实际姿态重建目标角。 */
} Struct_Gimbal_Target;

#endif
