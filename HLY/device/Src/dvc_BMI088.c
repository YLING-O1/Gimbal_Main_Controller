/**
 * @file dvc_BMI088.c
 * @brief BMI088 的 SPI 通信、初始化及采样数据换算实现。
 * @author YLING
 * @date 2026/11/19
 *
 * 加速度计和陀螺仪共用 SPI1，片选分别使用工程定义的 CS_Accel 和 CS_Gyro。
 * SPI 事务由 drv_spi 执行；本模块负责器件配置、寄存器读取和物理量换算。
 */
#include "dvc_BMI088.h"
#include "drv_spi.h"
#include "spi.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* 区分要访问的传感器，用于选择片选引脚和读取协议。 */
typedef enum { ACCEL, GYRO } Sensor;

/* 寄存器地址、软复位命令和通信长度。地址在对应传感器的寄存器空间内解释。 */
enum {
    CHIP_ID = 0x00,                  /* 两个传感器各自的芯片标识寄存器。 */
    ACC_X_LSB = 0x12, ACC_TEMP_MSB = 0x22, /* 加速度 X 轴低字节、温度高字节。 */
    ACC_CONF = 0x40, ACC_RANGE = 0x41, /* 加速度计采样配置、量程配置。 */
    ACC_PWR_CONF = 0x7C, ACC_PWR_CTRL = 0x7D, ACC_SOFTRESET = 0x7E, /* 电源配置、测量使能、软复位。 */
    GYRO_X_LSB = 0x02, GYRO_RANGE = 0x0F, GYRO_BANDWIDTH = 0x10, /* 陀螺仪数据起始地址、量程、带宽。 */
    GYRO_SOFTRESET = 0x14, RESET_CMD = 0xB6, /* 陀螺仪软复位地址、两个传感器的复位命令。 */
    XYZ_BYTES = 6, SPI_TIMEOUT_MS = 10 /* 三轴各占 2 字节；单次 SPI 传输超时为 10 ms。 */
};

/* 仅当芯片检查、复位和全部配置均成功后置为 true。 */
static bool initialized;

static const Drv_SPI_Device devices[] = {
    [ACCEL] = {&hspi1, CS_Accel_GPIO_Port, CS_Accel_Pin},
    [GYRO]  = {&hspi1, CS_Gyro_GPIO_Port, CS_Gyro_Pin}
};

/**
 * @brief 对加速度计或陀螺仪执行一次 SPI 全双工传输。
 *
 * @param[in] sensor 目标传感器：ACCEL 为加速度计，GYRO 为陀螺仪。
 * @param[in] tx 发送缓冲区，包含寄存器地址及后续数据或占位字节。
 * @param[out] rx 接收缓冲区，至少可容纳 length 字节。
 * @param[in] length 本次收发的字节数。
 * @param[in] timeout 本次 SPI 传输的超时时间，单位 ms。
 * @return 成功返回 BMI088_OK，超时返回 BMI088_TIMEOUT，其他传输错误返回 BMI088_SPI_ERROR。
 */
static Enum_BMI088_Status transfer(Sensor sensor, uint8_t *tx, uint8_t *rx, uint16_t length, uint32_t timeout)
{
    HAL_StatusTypeDef result = Drv_SPI_Transfer(&devices[sensor], tx, rx, length, timeout);
    if (result == HAL_TIMEOUT) return BMI088_TIMEOUT;
    return result == HAL_OK ? BMI088_OK : BMI088_SPI_ERROR;
}

/**
 * @brief 从目标传感器的起始寄存器连续读取指定数量的字节。
 *
 * @param[in] sensor 目标传感器，决定片选引脚和需要跳过的占位字节数。
 * @param[in] reg 起始寄存器地址，不含读标志位。
 * @param[out] data 接收缓冲区，至少可容纳 count 字节；失败时保留原值。
 * @param[in] count 要读取的有效字节数，不能超过 XYZ_BYTES（6 字节）。
 * @param[in] start 整组读取开始时的 HAL_GetTick() 值，单位 ms。
 * @param[in] budget 从 start 起算的整组读取时限，单位 ms。
 * @return 成功返回 BMI088_OK，预算耗尽或传输超时返回 BMI088_TIMEOUT，其他传输错误返回 BMI088_SPI_ERROR。
 */
static Enum_BMI088_Status read_window(Sensor sensor, uint8_t reg, uint8_t *data, uint8_t count,
                                 uint32_t start, uint32_t budget)
{
    /* 最大接收长度：1 字节地址 + 1 字节加速度计占位 + 6 字节三轴数据。 */
    uint8_t tx[2 + XYZ_BYTES] = {0};
    uint8_t rx[sizeof(tx)];
    /* 加速度计需跳过地址阶段和额外占位字节，陀螺仪只需跳过地址阶段。 */
    uint8_t offset = sensor == ACCEL ? 2U : 1U;
    tx[0] = reg | 0x80U; /* 地址最高位置 1 表示读操作，其余发送字节用于产生时钟。 */
    uint32_t elapsed = HAL_GetTick() - start;
    if (elapsed >= budget) return BMI088_TIMEOUT;
    Enum_BMI088_Status status = transfer(sensor, tx, rx, offset + count, budget - elapsed);
    if (status == BMI088_OK) {
        /* 去掉无效前缀，只向调用者复制有效寄存器数据。 */
        memcpy(data, rx + offset, count);
    }
    return status;
}

/**
 * @brief 写入一个寄存器，随后等待 2 ms 再返回。
 *
 * @param[in] sensor 要写入的加速度计或陀螺仪。
 * @param[in] reg 目标寄存器地址，最高位必须为 0（写操作）。
 * @param[in] value 要写入的单字节寄存器值。
 * @return 写入成功返回 BMI088_OK；超时返回 BMI088_TIMEOUT，其他传输错误返回 BMI088_SPI_ERROR。
 */
static Enum_BMI088_Status write_register(Sensor sensor, uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg, value}; /* 先发送寄存器地址，再发送配置值。 */
    uint8_t rx[2]; /* 全双工接口仍需接收缓冲区，写操作不使用其内容。 */
    Enum_BMI088_Status status = transfer(sensor, tx, rx, sizeof(tx), SPI_TIMEOUT_MS);
    HAL_Delay(2); /* 等待写操作生效，也覆盖挂起模式下的写入间隔要求。 */
    return status;
}

/**
 * @brief 依次读取并核对加速度计和陀螺仪的芯片标识。
 *
 * @param[in] start 整组读取开始时的 HAL_GetTick() 值，单位 ms。
 * @param[in] budget 两次标识读取共用的时限，从 start 起算，单位 ms。
 * @return 两个标识均匹配时返回 BMI088_OK；标识不符时返回 BMI088_ACC_ID_ERROR 或
 *         BMI088_GYRO_ID_ERROR，读取失败时返回相应的通信或超时状态。
 */
static Enum_BMI088_Status check_chip_ids(uint32_t start, uint32_t budget)
{
    uint8_t id;
    Enum_BMI088_Status status = read_window(ACCEL, CHIP_ID, &id, 1, start, budget);
    if (status != BMI088_OK) {
        return status;
    }
    if (id != 0x1E) { /* 加速度计的预期芯片标识。 */
        return BMI088_ACC_ID_ERROR;
    }
    status = read_window(GYRO, CHIP_ID, &id, 1, start, budget);
    if (status != BMI088_OK) {
        return status;
    }
    return id == 0x0F ? BMI088_OK : BMI088_GYRO_ID_ERROR; /* 陀螺仪的预期芯片标识。 */
}

/**
 * @brief 通过首次片选传输使加速度计进入 SPI 模式，然后检查两个传感器的芯片标识。
 *
 * @return 两个传感器均通过检查时返回 BMI088_OK；否则返回传输、超时或芯片标识错误。
 */
static Enum_BMI088_Status probe(void)
{
    /* 首次传输结束并释放加速度计片选 CSB1 后，完成其 SPI 模式选择。
     * 此次读取结果只作占位，等待后再正式检查芯片标识。 */
    uint8_t dummy;
    Enum_BMI088_Status status = read_window(ACCEL, CHIP_ID, &dummy, 1,
                                            HAL_GetTick(), SPI_TIMEOUT_MS);
    if (status != BMI088_OK) 
    {
        return status;
    }
    HAL_Delay(1);
    return check_chip_ids(HAL_GetTick(), SPI_TIMEOUT_MS);
}

/**
 * @brief 探测并软复位两个传感器，再次探测后写入配置并回读校验。
 *
 * @return 全部配置生效并通过校验时返回 BMI088_OK；失败时返回对应错误并保留未初始化状态。
 * @note 调用前须完成 GPIO 和 SPI1 初始化。此函数使用阻塞延时，须在允许系统节拍运行的非中断环境中调用。
 */
Enum_BMI088_Status BMI088_Init(void)
{
    /* 每项包含目标传感器、寄存器地址、配置值和有效位掩码。
     * 回读时只比较掩码选中的位，避免未参与配置的位影响校验。 */
    static const struct 
    {
        Sensor sensor;
        uint8_t reg, value, mask;
    } settings[] = 
    {
        {ACCEL, ACC_PWR_CONF,  0x00, 0x03}, /* 加速度计进入工作模式。 */
        {ACCEL, ACC_PWR_CTRL,  0x04, 0x04}, /* 使能加速度测量。 */
        {ACCEL, ACC_CONF,      0xAA, 0xFF}, /* 输出数据率 400 Hz，普通带宽模式。 */
        {ACCEL, ACC_RANGE,     0x01, 0x03}, /* 加速度量程 ±6 g。 */
        {GYRO, GYRO_RANGE,     0x00, 0x07}, /* 角速度量程 ±2000 °/s。 */
        {GYRO, GYRO_BANDWIDTH, 0x03, 0x07}  /* 输出数据率 400 Hz，带宽 47 Hz。 */
    };

    /* 重新初始化时先撤销就绪状态，防止失败后继续按已初始化处理。 */
    initialized = false;
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U) 
    {
        return BMI088_INVALID_ARGUMENT;
    }
    HAL_Delay(50); /* 等待上电稳定，陀螺仪启动可能需要 30 ms。 */
    Enum_BMI088_Status status = probe();
    if (status != BMI088_OK) 
    {
        return status;
    }
    /* 分别复位两个传感器，消除此前运行留下的配置。 */
    status = write_register(ACCEL, ACC_SOFTRESET, RESET_CMD);
    if (status != BMI088_OK) 
    {
        return status;
    }
    status = write_register(GYRO, GYRO_SOFTRESET, RESET_CMD);
    if (status != BMI088_OK) 
    {
        return status;
    }
    HAL_Delay(50); /* 等待软复位结束及器件重新启动。 */
    status = probe(); /* 软复位也会重置加速度计接口选择，因此需要重新探测。 */
    if (status != BMI088_OK) 
    {
        return status;
    }
    /* 逐项写入并回读校验；任一步失败都保留未初始化状态。 */
    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) 
    {
        uint8_t actual;
        status = write_register(settings[i].sensor, settings[i].reg, settings[i].value);
        if (status != BMI088_OK) 
        {
            return status;
        }
        status = read_window(settings[i].sensor, settings[i].reg, &actual, 1, 
                             HAL_GetTick(), SPI_TIMEOUT_MS);
        if (status != BMI088_OK) 
        {
            return status;
        }
        /* 只检查配置表中掩码指定的有效位是否与目标值一致。 */
        if ((actual & settings[i].mask) != settings[i].value) 
        {
            return BMI088_CONFIG_ERROR;
        }
    }
    HAL_Delay(10); /* 等待首次测量数据写入输出寄存器。 */
    initialized = true;
    return BMI088_OK;
}

/**
 * @brief 将某一轴低字节在前的两个寄存器字节解码为有符号原始值。
 *
 * @param[in] data 指向连续两个字节，data[0] 为低字节，data[1] 为高字节。
 * @return 符号扩展后的原始计数，范围为 -32768 至 32767，尚未换算为物理单位。
 */
static int32_t signed_axis(const uint8_t *data)
{
    /* 先按无符号数拼接，再对最高位为 1 的值减去 65536，完成补码符号扩展。 */
    int32_t value = data[0] | ((int32_t)data[1] << 8);
    return (value >= 32768) ? value - 65536 : value;
}

/**
 * @brief 读取加速度计的温度寄存器并换算为摄氏度。
 *
 * @param[out] value 温度输出指针，单位 ℃；读取失败时保留原值。
 * @param[in] start 整组读取开始时的 HAL_GetTick() 值，单位 ms。
 * @param[in] budget 从 start 起算的整组读取时限，单位 ms。
 * @return 寄存器读取成功返回 BMI088_OK，否则返回通信或超时状态。
 * @note 温度高字节为 0x80 时写入 NAN，此时寄存器读取本身仍返回 BMI088_OK。
 */
static Enum_BMI088_Status read_temperature(float *value, uint32_t start, uint32_t budget)
{
    uint8_t bytes[2];
    Enum_BMI088_Status status = read_window(ACCEL, ACC_TEMP_MSB, bytes, sizeof(bytes), start, budget);
    if (status != BMI088_OK) 
    {
        return status;
    }
    int32_t raw = ((int32_t)bytes[0] << 3) | (bytes[1] >> 5);
    if (raw >= 1024) {
        raw -= 2048;
    }
    *value = bytes[0] == 0x80U ? NAN : 23.0f + (float)raw * 0.125f;
    return BMI088_OK;
}

/**
 * @brief 核对加速度计标识后，独立读取并检查其内部温度。
 *
 * @param[out] temperature_c 接收温度的非空指针，单位 ℃；仅在成功时写入。
 * @return 温度有效时返回 BMI088_OK，温度无效时返回 BMI088_TEMP_INVALID；其他失败返回对应状态。
 * @note 须先成功初始化驱动，在允许系统节拍运行的非中断环境中调用。
 */
Enum_BMI088_Status BMI088_ReadTemperature(float *temperature_c)
{
    if (temperature_c == NULL || __get_IPSR() != 0U || __get_PRIMASK() != 0U) 
    {
        return BMI088_INVALID_ARGUMENT;
    }
    if (!initialized) 
    {
        return BMI088_NOT_INITIALIZED;
    }

    /* SPI 断开也可能读到全零；验证提供温度的加速度计，再发布结果。 */
    uint32_t start = HAL_GetTick();
    uint8_t id;
    Enum_BMI088_Status status = read_window(ACCEL, CHIP_ID, &id, 1U, start, SPI_TIMEOUT_MS);
    if (status != BMI088_OK) 
    {
        return status;
    }
    if (id != 0x1E) 
    {
        return BMI088_ACC_ID_ERROR;
    }
    float measured;
    status = read_temperature(&measured, start, SPI_TIMEOUT_MS);
    if (status != BMI088_OK) 
    {
        return status;
    }
    if (HAL_GetTick() - start >= SPI_TIMEOUT_MS) 
    {
        return BMI088_TIMEOUT;
    }
    if (!isfinite(measured)) 
    {
        return BMI088_TEMP_INVALID;
    }
    *temperature_c = measured;
    return BMI088_OK;
}

/**
 * @brief 使用默认的 SPI_TIMEOUT_MS（10 ms）总时限读取一组加速度、角速度和温度。
 *
 * @param[out] sample 接收整组数据的非空指针；失败时保留原值。
 * @return 与 BMI088_Read_Timed() 相同，成功返回 BMI088_OK，失败返回对应状态。
 */
Enum_BMI088_Status BMI088_Read(Struct_BMI088_Data *sample)
{
    return BMI088_Read_Timed(sample, SPI_TIMEOUT_MS);
}

/**
 * @brief 在给定总时限内校验芯片标识，依次读取三轴加速度、三轴角速度和温度。
 *
 * @param[out] sample 接收加速度（m/s²）、角速度（rad/s）、温度（℃）及主机读取完成时间（ms）的非空指针。
 * @param[in] budget_ms 整组读取共用的时限，单位 ms，必须大于 0。
 * @return 完成整组读取返回 BMI088_OK，超时返回 BMI088_TIMEOUT；其他失败返回对应状态，sample 保留原值。
 * @note 须在允许系统节拍运行的非中断环境中调用。两组三轴数据分别读取，不保证采样时刻相同。
 *       温度通道无有效结果时，整组读取仍可成功，此时 temperature_c 为 NAN。
 */
Enum_BMI088_Status BMI088_Read_Timed(Struct_BMI088_Data *sample, uint32_t budget_ms)
{
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U || budget_ms == 0U) return BMI088_INVALID_ARGUMENT;
    uint32_t start = HAL_GetTick();
    /* 加速度和角速度各 6 字节，温度占 2 字节。 */
    uint8_t accel[XYZ_BYTES], gyro[XYZ_BYTES];
    float temperature;
    if (sample == NULL) { /* 防止向空指针写入结果。 */
        return BMI088_INVALID_ARGUMENT;
    }
    if (!initialized) { /* 配置未完成时不允许发布采样数据。 */
        return BMI088_NOT_INITIALIZED;
    }
    /* SPI 没有从机应答机制，先检查芯片标识，以识别断开等异常，
     * 避免把总线上的全零或全一数据当成正常采样结果。 */
    Enum_BMI088_Status status = check_chip_ids(start, budget_ms);
    if (status != BMI088_OK)
    {
        return status;
    }
    /* 从各自的 X 轴低字节开始连续读取 X、Y、Z 三轴数据。 */
    status = read_window(ACCEL, ACC_X_LSB, accel, sizeof(accel), start, budget_ms);
    if (status != BMI088_OK)
    {
        return status;
    }
    status = read_window(GYRO, GYRO_X_LSB, gyro, sizeof(gyro), start, budget_ms);
    if (status != BMI088_OK)
    {
        return status;
    }
    /* 温度寄存器位于加速度计中，高字节在前，与三轴数据字节序不同。 */
    status = read_temperature(&temperature, start, budget_ms);
    if (status != BMI088_OK)
    {
        return status;
    }

    /* 以下比例系数必须与初始化时选择的量程一致。
     * 加速度：原始值 / 32768 × 6 g × 9.80665，得到 m/s²。
     * 角速度：原始值 / 32768 × 2000 °/s × π/180，得到 rad/s。 */
    uint32_t finished = HAL_GetTick();
    if (finished - start >= budget_ms) return BMI088_TIMEOUT;
    sample->read_complete_ms = finished;
    const float accel_scale = 6.0f * 9.80665f / 32768.0f;
    const float gyro_scale = 2000.0f * 0.01745329252f / 32768.0f;
    sample->accel_x_m_s2 = signed_axis(&accel[0]) * accel_scale;
    sample->accel_y_m_s2 = signed_axis(&accel[2]) * accel_scale;
    sample->accel_z_m_s2 = signed_axis(&accel[4]) * accel_scale;
    sample->gyro_x_rad_s = signed_axis(&gyro[0]) * gyro_scale;
    sample->gyro_y_rad_s = signed_axis(&gyro[2]) * gyro_scale;
    sample->gyro_z_rad_s = signed_axis(&gyro[4]) * gyro_scale;
    sample->temperature_c = temperature;
    return BMI088_OK;
}
