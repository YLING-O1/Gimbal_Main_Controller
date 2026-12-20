/**
 * @file app_remote_control.h
 * @brief 遥控通道脉宽范围、开关状态和控制入口。
 * @author YLING
 * @date 2026/12/20
 *
 * 声明整车使能、底盘模式、发射状态与云台模式，以及 CRSF 初始化状态。
 * 通道脉宽以 µs 为单位，摇杆中位为 1500 µs。
 */

#ifndef GIMBAL_MAIN_CONTROLLER_APP_REMOTE_H
#define GIMBAL_MAIN_CONTROLLER_APP_REMOTE_H

#include "stm32g4xx_hal.h"

#define RC_CH_MIN_US                    1000U
#define RC_CH_MID_US                    1500U
#define RC_CH_MAX_US                    2000U
#define RC_CH_VALID_MIN_US              900U
#define RC_CH_VALID_MAX_US              2100U

/**
 * @brief 遥控器四个开关的状态取值。
 *
 * SA、SB、SC 和 SD 分别使用本枚举中的一组取值，对应整车使能、底盘、发射机构和云台。
 */
typedef enum
{
    // SA 整车使能
    Robot_Enable = 0,      /**< SA 允许整车控制。 */
    Robot_Disable,         /**< SA 使整车失能。 */

    // SB 底盘模式
    CHASSIS_LOCK,          /**< SB 选择底盘锁定。 */
    CHASSIS_FOLLOW,        /**< SB 选择底盘跟随。 */
    CHASSIS_SPIN,          /**< SB 选择底盘旋转。 */

    // SC 发射机构
    SHOOT_STOP,            /**< SC 请求停止摩擦轮和供弹。 */
    SHOOT_READY,           /**< SC 请求摩擦轮预热，停止供弹。 */
    SHOOT_FIRE,            /**< SC 请求摩擦轮运转并供弹。 */

    // SD 云台模式
    GIMBAL_STABILIZATION,  /**< SD 选择云台自稳模式。 */
    GIMBAL_MANUAL          /**< SD 选择云台手动模式。 */
} Enum_Remote_Control_State;

extern Enum_Remote_Control_State SA_State;
extern Enum_Remote_Control_State SB_State;
extern Enum_Remote_Control_State SC_State;
extern Enum_Remote_Control_State SD_State;

extern HAL_StatusTypeDef crsf_init_status;

/**
 * @brief 轮询 CRSF 并按遥控开关更新整车控制请求。
 *
 * 处理使能、底盘、发射和云台模式，在使能状态下收到新通道帧时向底盘转发。
 * 失控或整车失能时清空自稳输入、请求停射并撤销云台目标同步。
 */
void App_Remote_Control(void);

#endif //GIMBAL_MAIN_CONTROLLER_APP_REMOTE_H
