/**
 * @file app_motor.c
 * @brief 发射机构与云台电机的初始化、反馈分发和目标设置。
 * @author YLING
 * @date 2026/12/20
 *
 * 在 FDCAN2 上管理两台 M3508、一台 M2006 和两台 RS05，按帧类型及电机 ID 更新反馈。
 * 目标设置接口写入角度和角速度，周期控制任务负责后续计算与发送。
 */

#include "stm32g4xx_hal.h"
#include "alg_PID.h"
#include "app_motor.h"

Struct_RM_Motor_M3508 Friction_Wheel_Motor_Left;
Struct_RM_Motor_M3508 Friction_Wheel_Motor_Right;
Struct_RM_Motor_M2006 Feeding_Disc_Motor;

Struct_RobStride_Motor_RS05 Gimbal_Yaw_Motor;
Struct_RobStride_Motor_RS05 Gimbal_Pitch_Motor;

//以下定义的参数用于调电机PID
float Friction_Wheel_Motor_Left_Torque = 0.0f;
float Friction_Wheel_Motor_Left_Omega = 0.0f;

float Friction_Wheel_Motor_Right_Torque = 0.0f;
float Friction_Wheel_Motor_Right_Omega = 0.0f;

float Feeding_Disc_Motor_Torque = 0.0f;
float Feeding_Disc_Motor_Omega = 0.0f;
float Feeding_Disc_Motor_Angle = 0.0f;

float Gimbal_Yaw_Motor_Torque = 0.0f;
float Gimbal_Yaw_Motor_Omega = 0.0f;
float Gimbal_Yaw_Motor_Angle = 0.0f;

float Gimbal_Pitch_Motor_Torque = 0.0f;
float Gimbal_Pitch_Motor_Omega = 0.0f;
float Gimbal_Pitch_Motor_Angle = 0.0f;

/**
 * @brief 在 RS05 初始化期间等待 FDCAN 发送槽。
 *
 * 检测到空闲槽或等待达到 5 ms 时退出，超时退出后仍由后续发送接口处理入队结果。
 */
static void RS05_Init_Wait_TxSlot(FDCAN_HandleTypeDef *hfdcan)
{
    uint32_t start = HAL_GetTick();
    while (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
    {
        if ((HAL_GetTick() - start) >= 5U)
        {
            break;
        }
    }
}

/**
 * @brief 对云台电流指令做对称限幅。
 *
 * 输入和上限单位为 A，abs_max 应为非负有限值。电流指令为 NaN 或无穷大时返回零。
 */
float Gimbal_Clamp_Current(float value, float abs_max)
{
    if (!isfinite(value))
    {
        return 0.0f;
    }
    if (value > abs_max)
    {
        return abs_max;
    }
    if (value < -abs_max)
    {
        return -abs_max;
    }
    return value;
}

/**
 * @brief 初始化 FDCAN2、发射机构电机与双轴云台电机。
 *
 * 注册反馈回调，配置两侧摩擦轮、拨弹盘和双轴 RS05 的 PID，再向 RS05 请求电流模式和使能。
 * 初始化包含阻塞延时，应在系统节拍正常运行的前台执行。
 */
void App_Gimbal_Motor_Init(void)
{
    CAN_Init(&hfdcan2, App_Gimbal_Motor_Callback);

    //两个摩擦轮电机
    DJI_M3508_Init(&hfdcan2, &Friction_Wheel_Motor_Left, RM_Motor_ID_0x205, Control_Method_OMEGA,
                   1.0f, 10.0f);
    DJI_M3508_Init(&hfdcan2, &Friction_Wheel_Motor_Right, RM_Motor_ID_0x206, Control_Method_OMEGA,
                   1.0f, 10.0f);
    PID_Init(&Friction_Wheel_Motor_Left.PID_Omega, 165.0f, 600.0f, 0.0f, 0.0f, 3000.0f,
             12000.0f, 0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             5.0f, 15.0f, 0.0f, PID_D_First_Enable);
    PID_Init(&Friction_Wheel_Motor_Right.PID_Omega, 165.0f, 600.0f, 0.0f, 0.0f, 3000.0f,
             12000.0f, 0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             5.0f, 15.0f, 0.0f, PID_D_First_Enable);

    //拨弹盘电机
    DJI_M2006_Init(&hfdcan2, &Feeding_Disc_Motor, RM_Motor_ID_0x207, Control_Method_OMEGA,
                   36.0f, 4.0f);
    PID_Init(&Feeding_Disc_Motor.PID_Omega, 2000.0f, 14000.0f, 0.0f, 0.0f, 3000.0f,
             8000.0f, 0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             1.0f, 3.0f, 0.0f, PID_D_First_Enable);
    PID_Init(&Feeding_Disc_Motor.PID_Angle, 50.0f, 0.0f, 0.0f, 0.0f, 0.5f,
             4.0f, 0.001f, 0.002f, PID_Dead_Zone_Continuous_Enable,
             0.0f, 0.0f, 0.0f, PID_D_First_Enable);

    //云台Yaw轴电机和Pitch轴电机
    RobStride_RS05_Init(&hfdcan2, &Gimbal_Yaw_Motor, 0xFD, 0x0B);
    PID_Init(&Gimbal_Yaw_Motor.PID_Omega, 2.5f, 8.0f, 0.0f, 0.0f,
            2.0f, 10.0f,                                               // 积分输出限幅、总输出限幅：A
            0.001f, 0.0f,                                                   // 计算周期：s；速度死区：rad/s
            PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,
            PID_D_First_Enable);
    PID_Init(&Gimbal_Yaw_Motor.PID_Angle, 1.0f, 0.0f, 0.0f, 0.0f,
             0.1f, 4.0f,                                               // 积分输出限幅、总输出限幅：rad/s
             0.001f, 0.0f,                                                  // 计算周期：s；角度死区：rad
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,
             PID_D_First_Enable);
    RobStride_RS05_Set_Control_Method(&Gimbal_Yaw_Motor, Control_Method_OMEGA);
    RS05_Init_Wait_TxSlot(&hfdcan2);
    Private_RobStride_RS05_Set_Mode(&hfdcan2, &Gimbal_Yaw_Motor, 0x7005, 0x3);
    HAL_Delay(2);
    RS05_Init_Wait_TxSlot(&hfdcan2);
    Private_RobStride_RS05_Enable(&hfdcan2, &Gimbal_Yaw_Motor);
    HAL_Delay(2);

    RobStride_RS05_Init(&hfdcan2, &Gimbal_Pitch_Motor, 0xFD, 0x0C);
    PID_Init(&Gimbal_Pitch_Motor.PID_Omega, 1.5f, 4.0f, 0.0f, 0.0f,
             2.0f, 4.0f,                                                 // 积分限幅 2A（托重力）、总输出限幅 4A
             0.001f, 0.0f,                                                    // 计算周期：s；速度死区：rad/s
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,
             PID_D_First_Enable);
    PID_Init(&Gimbal_Pitch_Motor.PID_Angle, 8.0f, 0.0f, 0.0f, 0.0f,
             0.2f, 2.5f,                                                 // 总输出限幅 2.5 rad/s
             0.001f, 0.0f,                                                    // 计算周期：s；角度死区：rad
             PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f,
             PID_D_First_Enable);
    RobStride_RS05_Set_Control_Method(&Gimbal_Pitch_Motor, Control_Method_ANGLE);
    RS05_Init_Wait_TxSlot(&hfdcan2);
    Private_RobStride_RS05_Set_Mode(&hfdcan2, &Gimbal_Pitch_Motor, 0x7005, 0x3);
    HAL_Delay(2);
    RS05_Init_Wait_TxSlot(&hfdcan2);
    Private_RobStride_RS05_Enable(&hfdcan2, &Gimbal_Pitch_Motor);
    HAL_Delay(2);
}

/**
 * @brief 分发 FDCAN2 电机反馈并更新应用层缓存。
 *
 * 按标准帧 ID 区分两侧摩擦轮与拨弹盘，按扩展帧中的主机和电机 ID 区分两轴 RS05。
 */
void App_Gimbal_Motor_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer)
{
    if (Rx_Buffer->Header.RxFrameType != FDCAN_DATA_FRAME || Rx_Buffer->Header.DataLength != FDCAN_DLC_BYTES_8)
    {
        return;
    }

    if (Rx_Buffer->Header.IdType == FDCAN_EXTENDED_ID)
    {
        uint32_t id = Rx_Buffer->Header.Identifier;
        uint32_t comm_type = BIT28_BIT24(id);
        if (BIT7_BIT0(id) != 0xFD)
        {
            return;
        }

        if (comm_type == 0x02U)
        {
            switch (BIT15_BIT8(id))
            {
            case 0x0B:
                RobStride_RS05_CAN_RxCpltCallback(&Gimbal_Yaw_Motor, id, Rx_Buffer->Rx_Data);
                Gimbal_Yaw_Motor_Angle  = Gimbal_Yaw_Motor.mechPos_valid
                                        ? Gimbal_Yaw_Motor.mechPos
                                        : RobStride_RS05_Get_Now_Angle(&Gimbal_Yaw_Motor);
                Gimbal_Yaw_Motor_Omega  = RobStride_RS05_Get_Now_Omega(&Gimbal_Yaw_Motor);
                Gimbal_Yaw_Motor_Torque = RobStride_RS05_Get_Now_Torque(&Gimbal_Yaw_Motor);
                break;
            case 0x0C:
                RobStride_RS05_CAN_RxCpltCallback(&Gimbal_Pitch_Motor, id, Rx_Buffer->Rx_Data);
                Gimbal_Pitch_Motor_Angle  = RobStride_RS05_Get_Now_Angle(&Gimbal_Pitch_Motor);
                Gimbal_Pitch_Motor_Omega  = RobStride_RS05_Get_Now_Omega(&Gimbal_Pitch_Motor);
                Gimbal_Pitch_Motor_Torque = RobStride_RS05_Get_Now_Torque(&Gimbal_Pitch_Motor);
                break;
            default:
                break;
            }
        }
        else if ((comm_type == 0x11U) && (BIT15_BIT8(id) == 0x0B))
        {
            RobStride_RS05_Param_RxCpltCallback(&Gimbal_Yaw_Motor, Rx_Buffer->Rx_Data);
            if (Gimbal_Yaw_Motor.mechPos_valid)
            {
                Gimbal_Yaw_Motor_Angle = Gimbal_Yaw_Motor.mechPos;
            }
        }
        return;
    }

    switch (Rx_Buffer->Header.Identifier)
    {
        case 0x205:
            DJI_M3508_CAN_RxCpltCallback(&Friction_Wheel_Motor_Left, Rx_Buffer->Rx_Data);
            Friction_Wheel_Motor_Left_Torque = DJI_M3508_Get_Now_Torque(&Friction_Wheel_Motor_Left);
            Friction_Wheel_Motor_Left_Omega = DJI_M3508_Get_Now_Omega(&Friction_Wheel_Motor_Left);
            break;
        case 0x206:
            DJI_M3508_CAN_RxCpltCallback(&Friction_Wheel_Motor_Right, Rx_Buffer->Rx_Data);
            Friction_Wheel_Motor_Right_Torque = DJI_M3508_Get_Now_Torque(&Friction_Wheel_Motor_Right);
            Friction_Wheel_Motor_Right_Omega = DJI_M3508_Get_Now_Omega(&Friction_Wheel_Motor_Right);
            break;
        case 0x207:
            DJI_M2006_CAN_RxCpltCallback(&Feeding_Disc_Motor, Rx_Buffer->Rx_Data);
            Feeding_Disc_Motor_Torque = DJI_M2006_Get_Now_Torque(&Feeding_Disc_Motor);
            Feeding_Disc_Motor_Omega = DJI_M2006_Get_Now_Omega(&Feeding_Disc_Motor);
            Feeding_Disc_Motor_Angle = DJI_M2006_Get_Now_Angle(&Feeding_Disc_Motor);
            break;
        default:
            break;
    }
}

/**
 * @brief 写入发射机构和手动云台的电机目标。
 *
 * 设置两侧摩擦轮、拨弹盘及 Yaw 的目标角速度（rad/s）和 Pitch 目标角（rad）。
 * 当前实现未使用 gimbal_yaw_motor_angle，电机计算与发送由周期任务处理。
 */
void App_Gimbal_Motor_Run(float friction_wheel_motor_left_target_omega,
                          float  friction_wheel_motor_right_target_omega,
                          float feeding_disc_motor_target_omega,
                          float gimbal_yaw_motor_omega,
                          float gimbal_yaw_motor_angle,
                          float gimbal_pitch_motor_angle)
{
    DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Left, friction_wheel_motor_left_target_omega);
    DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Right, friction_wheel_motor_right_target_omega);

    DJI_M2006_Set_Target_Omega(&Feeding_Disc_Motor, feeding_disc_motor_target_omega);

    RobStride_RS05_Set_Target_Omega(&Gimbal_Yaw_Motor, gimbal_yaw_motor_omega);
    //RobStride_RS05_Set_Target_Angle(&Gimbal_Yaw_Motor, gimbal_yaw_motor_angle);
    RobStride_RS05_Set_Target_Angle(&Gimbal_Pitch_Motor, gimbal_pitch_motor_angle);
}
