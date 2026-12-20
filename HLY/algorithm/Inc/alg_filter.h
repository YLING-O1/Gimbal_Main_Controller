/**
 * @file alg_filter.h
 * @brief Fourier 滤波器和标量 Kalman 滤波器的数据结构及接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 声明低通、高通、带通、带阻滤波配置，以及采样输入和周期计算接口。
 * Fourier 滤波器使用动态缓冲区，停止使用时应调用对应释放接口。
 */


#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_FILTER_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_FILTER_H

#include <stdint.h>
#include <math.h>
#include <stdlib.h>

// 采样频率
#define FOURIER_FILTER_DEFAULT_SAMPLING_FREQUENCY (1000.0f)
#ifndef PI
#define PI 3.14159265358979323846f
#endif

/**
 * @brief Fourier 滤波器的频率响应类型。
 *
 * 初始化时按类型选择低、高截止频率，结合采样频率生成卷积系数。
 */
typedef enum
{
    Filter_Fourier_Type_LOWPASS = 0,  /**< 低通，保留低于 Frequency_Low 的频率分量。 */
    Filter_Fourier_Type_HIGHPASS,     /**< 高通，保留高于 Frequency_High 的频率分量。 */
    Filter_Fourier_Type_BANDPASS,     /**< 带通，保留两个截止频率之间的分量。 */
    Filter_Fourier_Type_BANDSTOP,     /**< 带阻，抑制两个截止频率之间的分量。 */
} Enum_Filter_Fourier_Type;

/**
 * @brief Fourier 滤波器的配置、卷积系数与采样缓冲区。
 *
 * 每次写入新采样后执行周期卷积。系数数组与采样数组均由初始化函数分配，使用结束后调用 Free_Filter_Fourier 释放。
 */
typedef struct
{
    float Value_Constrain_Low;                     /**< 采样值下限，上下限同时为零时关闭输入限幅。 */
    float Value_Constrain_High;                    /**< 采样值上限，与下限使用相同的输入单位。 */

    Enum_Filter_Fourier_Type Filter_Fourier_Type;  /**< 生成卷积系数时选用的滤波类型。 */
    float Frequency_Low;                           /**< 低通截止频率或双边频带下界（Hz）。 */
    float Frequency_High;                          /**< 高通截止频率或双边频带上界（Hz）。 */
    float Sampling_Frequency;                      /**< 输入信号采样频率（Hz），应与实际采样周期匹配。 */
    uint32_t Filter_Fourier_Order;                 /**< 滤波阶数，卷积系数个数为阶数加一。 */

    float *System_Function;                        /**< 动态分配的滤波器卷积系数数组。 */
    float *Input_Signal;                           /**< 保存最近一组采样值的环形缓冲区。 */

    uint8_t Signal_Flag;                           /**< 下一次写入采样的位置，也是本次卷积的起始下标。 */
    float Out;                                     /**< 最近一次卷积计算得到的滤波值。 */
} Struct_Filter_Fourier;

/**
 * @brief 标量 Kalman 滤波器的测量值与估计状态。
 *
 * 每次更新先根据估计误差和测量误差计算增益，再用当前测量值修正估计结果。
 */
typedef struct
{
    float Error_Measure;   /**< 初始化时设定的测量误差。 */
    float Error_Estimate;  /**< 随滤波计算递推更新的估计误差。 */
    float Kalman_Gain;     /**< 当前测量值在本次估计修正中的权重。 */
    float Out;             /**< 最近一次更新后的状态估计值。 */
    float Now;             /**< 用于下次滤波计算的测量值。 */
} Struct_Filter_Kalman;

/* Fourier 滤波器函数声明 */
/**
 * @brief 初始化 Fourier 滤波器。
 *
 * 按采样频率及截止频率（Hz）计算卷积系数，分配两个长度为 order + 1 的数组。
 * 同一对象重新初始化前应先释放旧缓冲区。
 */
void Init_Filter_Fourier(Struct_Filter_Fourier *filter, uint32_t order, float constrain_low, float constrain_high, Enum_Filter_Fourier_Type type, float freq_low, float freq_high, float sampling_freq);
/**
 * @brief 释放 Fourier 滤波器的动态存储。
 *
 * 释放系数和采样数组并将两个指针置空，再次采样前需重新初始化。
 */
void Free_Filter_Fourier(Struct_Filter_Fourier *filter);
/**
 * @brief 读取 Fourier 滤波器的卷积输出。
 *
 * 读取最近一次卷积结果，未传入滤波器对象时返回零。
 */
float Get_Filter_Fourier_Out(Struct_Filter_Fourier *filter);
/**
 * @brief 向 Fourier 滤波器写入当前采样值。
 *
 * 上下限不全为零时先对输入限幅，再写入环形缓冲区。写入位置到达末尾后回到起点。
 */
void Set_Filter_Fourier_Now(Struct_Filter_Fourier *filter, float now);
/**
 * @brief 按采样周期执行一次 FIR 卷积。
 *
 * 以环形缓冲区的下一写入位置为起点，按系数顺序累加乘积并更新 Out。
 */
void Filter_Fourier_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Fourier *filter);

/* Kalman 滤波器函数声明 */
/**
 * @brief 初始化标量 Kalman 滤波器。
 *
 * 保存测量误差、初始测量值和估计误差，增益与输出从零开始。
 */
void Init_Filter_Kalman(Struct_Filter_Kalman *filter, float error_measure, float now, float error_estimate);
/**
 * @brief 读取 Kalman 滤波器的估计值。
 *
 * 返回最近一次递推得到的估计值，空指针时返回零。
 */
float Get_Filter_Kalman_Out(Struct_Filter_Kalman *filter);
/**
 * @brief 写入 Kalman 滤波器的当前测量值。
 *
 * 仅保存测量值，调用周期计算函数后才会更新估计值。
 */
void Set_Filter_Kalman_Now(Struct_Filter_Kalman *filter, float now);
/**
 * @brief 执行一次标量 Kalman 滤波更新。
 *
 * 先计算增益，再修正输出和估计误差。调用时应保证两项误差之和非零。
 */
void Filter_Kalman_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Kalman *filter);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_FILTER_H
