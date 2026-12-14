/**
 * @file alg_PID.h
 * @brief PID 控制器的数据结构、配置选项及对外接口声明。
 * @author YLING
 * @date 2026/11/15
 *
 * 定义 PID 控制状态、普通或连续死区及微分先行选项，提供参数设置和周期计算接口。
 * 积分与输出限幅、变速积分、积分分离等功能由参数配置，计算周期 D_T 的单位为秒。
 */

#ifndef ALG_PID_H
#define ALG_PID_H

#include <stddef.h>
#include <stdint.h>
#include "drv_math.h"

#ifdef __cplusplus
extern "C" {
#endif

//微分先行
typedef enum
{
    PID_D_First_Disable = 0,
    PID_D_First_Enable = 1,
}Enum_PID_D_First;

//连续死区
typedef enum
{
    PID_Dead_Zone_Continuous_Disable = 0,
    PID_Dead_Zone_Continuous_Enable = 1,
}Enum_PID_Dead_Zone_Continuous;

//PID结构体
typedef struct
{
    //读变量
    //输出值
    float Out;

    //读写变量
    //积分值（未乘 K_I 的误差时间积分）
    float I_Error;

    //目标值
    float Target;
    //当前值
    float Now;

    //写变量
    //比例系数
    float K_P;
    //积分系数
    float K_I;
    //微分系数
    float K_D;
    //目标值微分（速度）前馈系数，前馈量 = K_F * (Target - Pre_Target) / D_T
    float K_F;

    //内部变量
    //之前的当前值
    float Pre_Now;
    //之前的目标值
    float Pre_Target;
    //之前的输出值
    float Pre_Out;
    //之前的原始误差（Target - Now）
    float Pre_Error;
    //上一次滤波后的微分输出
    float Pre_D_Out;
    //上一次滤波后的前馈输出
    float Pre_F_Out;
    //历史状态有效标志（0表示首次计算或刚复位，首拍不输出微分与前馈）
    uint8_t History_Valid;

    //初始化相关常量
    //PID计时周期（秒，必须 > 0）
    float D_T;
    //死区（必须 >= 0），原始误差绝对值不大于此值时误差视为 0
    float Dead_Zone;
    //连续死区，0为普通死区，1为连续死区
    Enum_PID_Dead_Zone_Continuous Dead_Zone_Continuous;
    //微分先行
    Enum_PID_D_First D_First;

    //积分限幅（必须 >= 0），0为不限幅
    float I_Out_Max;
    //输出限幅（必须 >= 0），0为不限幅；启用时自动配合条件积分抗饱和
    float Out_Max;

    //变速积分定速内段阈值 A（必须 >= 0），仅在 I_Variable_Speed_B > 0 时生效，按原始误差绝对值判断
    float I_Variable_Speed_A;
    //变速积分变速区间 B（必须 >= 0），0为不启用变速积分；>0 时在 (A, A+B) 线性减速，>=A+B 停积
    float I_Variable_Speed_B;
    //积分分离阈值（必须 >= 0），0为不启用；>0 时按原始误差绝对值判断，大误差冻结同方向积分并允许反向消积分
    float I_Separate_Threshold;

    //微分一阶低通滤波时间常数 tau（单位：秒，必须 >= 0，0为不滤波）
    float D_Filter_Tau;
    //前馈一阶低通滤波时间常数 tau（单位：秒，必须 >= 0，0为不滤波）
    float F_Filter_Tau;
}Struct_PID;


void PID_Init(Struct_PID *pid, float k_p, float k_i, float k_d, float k_f, float i_out_max,float out_max,
              float d_t,float dead_zone, Enum_PID_Dead_Zone_Continuous dead_zone_continuous,
              float i_variable_a, float i_variable_b, float i_separate_threshold, Enum_PID_D_First d_first);

float PID_Get_I_Error(Struct_PID *pid);
float PID_Get_Out(Struct_PID *pid);

void PID_Set_K_P(Struct_PID *pid, float k_p);
void PID_Set_K_I(Struct_PID *pid, float k_i);
void PID_Set_K_D(Struct_PID *pid, float k_d);
void PID_Set_K_F(Struct_PID *pid, float k_f);
void PID_Set_I_Out_Max(Struct_PID *pid, float i_out_max);
void PID_Set_Out_Max(Struct_PID *pid, float out_max);
void PID_Set_I_Variable_Speed_A(Struct_PID *pid, float i_variable_a);
void PID_Set_I_Variable_Speed_B(Struct_PID *pid, float i_variable_b);
void PID_Set_I_Separate_Threshold(Struct_PID *pid, float i_separate_threshold);
void PID_Set_D_Filter_Tau(Struct_PID *pid, float d_filter_tau);
void PID_Set_F_Filter_Tau(Struct_PID *pid, float f_filter_tau);
void PID_Set_Target(Struct_PID *pid, float target);
void PID_Set_Now(Struct_PID *pid, float now);
void PID_Set_I_Error(Struct_PID *pid, float error);

// 清除积分、输出及微分/前馈历史（置为首拍状态），保留配置。
void PID_Reset(Struct_PID *pid);
// 非法输入或运算溢出时清零并返回 0，成功返回 1。
uint8_t PID_TIM_Adjust_PeriodElapsedCallback(Struct_PID *pid);

#ifdef __cplusplus
}
#endif

#endif //ALG_PID_H
