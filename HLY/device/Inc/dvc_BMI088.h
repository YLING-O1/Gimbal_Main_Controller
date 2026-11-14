/**
 * @file dvc_BMI088.h
 * @brief BMI088 加速度计和陀螺仪驱动接口。
 * @author YLING
 * @date 2026/11/13
 *
 * 两个传感器共用 SPI1，通过各自的片选引脚区分。
 * 对外提供初始化、三轴加速度、三轴角速度和独立温度读取接口。
 */

#ifndef GIMBAL_G4_DVC_BMI088_H
#define GIMBAL_G4_DVC_BMI088_H

#include <stdint.h>

#ifdef __cplusplus
/* 允许 C++ 代码按 C 语言的链接方式调用本驱动。 */
extern "C" {
#endif

/** @brief 驱动接口的执行结果，调用者应检查返回值后再使用采样数据。 */
typedef enum {
    BMI088_OK = 0,          /* 操作成功。 */
    BMI088_NOT_INITIALIZED, /* 尚未完成初始化，不能读取数据。 */
    BMI088_INVALID_ARGUMENT,/* 参数无效，例如采样结果指针为空。 */
    BMI088_SPI_ERROR,       /* SPI 传输未成功，包括超时或总线忙。 */
    BMI088_ACC_ID_ERROR,    /* 加速度计芯片标识与预期值不一致。 */
    BMI088_GYRO_ID_ERROR,   /* 陀螺仪芯片标识与预期值不一致。 */
    BMI088_CONFIG_ERROR,    /* 配置寄存器的回读校验失败。 */
    BMI088_TIMEOUT,         /* 一次完整读取超过调用方预算。 */
    BMI088_TEMP_INVALID     /* 独立温度读取未获得有效结果。 */
} BMI088_Status;

/** @brief 一次读取的物理量，各三轴数组按 X、Y、Z 顺序存放。 */
typedef struct {
    float accel_m_s2[3]; /* 加速度，单位 m/s²，包含重力分量，未进行零偏校正。 */
    float gyro_rad_s[3]; /* 角速度，单位 rad/s，未进行陀螺仪零偏校正。 */
    float temperature_c; /* 温度，单位 ℃；温度通道无有效结果时为 NAN。 */
    uint32_t read_complete_ms; /* 主机完成整组读取的时间，不是芯片内部采样时刻。 */
} BMI088_Sample;

/**
 * @brief 检查芯片标识、执行软复位并配置两个传感器。
 * @return 成功返回 BMI088_OK，失败返回对应的错误状态。
 * @note 必须先完成 MX_GPIO_Init() 和 MX_SPI1_Init()。
 *       本接口使用阻塞式 SPI 和启动延时，应由单个任务调用，避免并发访问。
 *       加速度计量程为 ±6 g，陀螺仪量程为 ±2000 °/s，输出数据率均为 400 Hz。
 *       允许再次调用以重新初始化；初始化失败后需先恢复初始化再读取。
 */
BMI088_Status BMI088_Init(void);

/**
 * @brief 阻塞读取最新的三轴加速度、三轴角速度和温度。
 * @param sample 用于接收结果的结构体指针，不能为 NULL。
 * @return 成功返回 BMI088_OK；参数无效、未初始化或通信异常时返回对应状态。
 * @note 加速度计和陀螺仪分别读取，不保证采样时刻同步；温度通道更新较慢。
 *       所有读取均成功后才更新 sample，失败时保留调用者原有数据。
 *       本接口与初始化接口共用 SPI1 和驱动状态，应在同一任务中串行调用。
 */
BMI088_Status BMI088_Read(BMI088_Sample *sample);

/** @brief 独立读取加速度计内部温度（℃）。仅在成功时写入结果，单前台任务调用。 */
BMI088_Status BMI088_ReadTemperature(float *temperature_c);
// 仅在允许 SysTick 运行的前台使用；预算覆盖本次读取的所有 SPI 事务。
BMI088_Status BMI088_Read_Timed(BMI088_Sample *sample, uint32_t budget_ms);

#ifdef __cplusplus
}
#endif

#endif /* 结束 BMI088 驱动头文件的重复包含保护。 */
