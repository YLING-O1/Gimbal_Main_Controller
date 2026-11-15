/**
 * @file drv_math.c
 * @brief 字节序转换、求和、sinc 计算及 RS05 协议量化。
 * @author YLING
 * @date 2026/11/15
 *
 * 实现 16 位和 32 位数据的原地字节序反转与拷贝转换。
 * 为算法层及设备驱动提供不同位宽的求和运算和 sinc 函数计算。
 */

#include "drv_math.h"
#include <string.h>

uint16_t float_to_uint16(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;

    // 限制范围，防止溢出
    if (x < x_min) x = x_min;
    else if (x > x_max) x = x_max;

    // 线性映射计算
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

/**
  * @brief 将浮点数映射为 32 位无符号整数
  * @param x_min   浮点数最小值
  * @param x_max   浮点数最大值
  * @return uint32_t 映射后的 32 位整数 (范围: 0 ~ 4294967295)
  */
uint32_t float_to_uint32(float x, float x_min, float x_max)
{
    // 1. 边界限制（Clamp），防止计算结果溢出 uint32_t 范围
    if (x <= x_min) return 0;
    if (x >= x_max) return 0xFFFFFFFF;

    // 2. 计算跨度
    double span = (double)x_max - (double)x_min;

    // 3. 线性映射
    // 使用 double 进行计算：(x - min) / span * (2^32 - 1)
    // 加上 0.5 是为了实现四舍五入，而不是简单的向下取整
    return (uint32_t)((((double)x - (double)x_min) * 4294967295.0 / span) + 0.5);
}

/**
 * @brief 16位大小端转换
 *
 * @param Address 地址
 */
void Math_Endian_Reverse_16(void *Address)
{
    uint8_t *temp_address_8 = (uint8_t *)Address;
    uint16_t *temp_address_16 = (uint16_t *)Address;
    *temp_address_16 = (uint16_t)((temp_address_8[0] << 8) | temp_address_8[1]);
}

/**
 * @brief 16位大小端转换 (拷贝模式)
 *
 * @param Source 源数据地址
 * @param Destination 目标存储地址
 */
void Math_Endian_Reverse_16_Copy(void *Source, void *Destination)
{
    uint8_t *temp_source, *temp_destination;
    temp_source = (uint8_t *)Source;
    temp_destination = (uint8_t *)Destination;

    temp_destination[0] = temp_source[1];
    temp_destination[1] = temp_source[0];
}

/**
 * @brief 32位大小端转换
 *
 * @param Address 地址
 */
void Math_Endian_Reverse_32(void *Address)
{
    uint8_t *temp_address_8 = (uint8_t *)Address;
    uint32_t *temp_address_32 = (uint32_t *)Address;
    *temp_address_32 = (uint32_t)((temp_address_8[0] << 24) | (temp_address_8[1] << 16) | (temp_address_8[2] << 8) | temp_address_8[3]);
}

/**
 * @brief 32位大小端转换 (拷贝模式)
 *
 * @param Source 源数据地址
 * @param Destination 目标存储地址
 */
void Math_Endian_Reverse_32_Copy(void *Source, void *Destination)
{
    uint8_t *temp_source, *temp_destination;
    temp_source = (uint8_t *)Source;
    temp_destination = (uint8_t *)Destination;

    temp_destination[0] = temp_source[3];
    temp_destination[1] = temp_source[2];
    temp_destination[2] = temp_source[1];
    temp_destination[3] = temp_source[0];
}

/**
 * @brief 求和
 *
 * @param Address 起始地址
 * @param Length 被加的数据的数量, 注意不是字节数
 * @return uint8_t 结果
 */
uint8_t Math_Sum_8(uint8_t *Address, uint32_t Length)
{
    uint8_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return (sum);
}

/**
 * @brief 求和
 *
 * @param Address 起始地址
 * @param Length 被加的数据的数量, 注意不是字节数
 * @return uint16_t 结果
 */
uint16_t Math_Sum_16(uint16_t *Address, uint32_t Length)
{
    uint16_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return (sum);
}

/**
 * @brief 求和
 *
 * @param Address 起始地址
 * @param Length 被加的数据的数量, 注意不是字节数
 * @return uint32_t 结果
 */
uint32_t Math_Sum_32(uint32_t *Address, uint32_t Length)
{
    uint32_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return (sum);
}

/**
 * @brief sinc函数的实现
 *
 * @param x 输入
 * @return float 输出
 */
float Math_Sinc(float x)
{
    //分母为0则按极限求法，调用宏 MATH_ABS
    if (MATH_ABS(x) <= 2.0f * FLT_EPSILON)
    {
        return (1.0f);
    }

    // 在标准 C 语言中处理 float 类型的 sin 需要用 sinf
    return (sinf(x) / x);
}
