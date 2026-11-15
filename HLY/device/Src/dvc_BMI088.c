/**
 * @file dvc_BMI088.c
 * @brief BMI088 的 SPI 通信、初始化及采样数据换算实现。
 * @author YLING
 * @date 2026/11/15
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
 * @brief 对指定传感器执行一次完整的 SPI 全双工传输。
 * @param sensor 要访问的加速度计或陀螺仪。
 * @param tx 发送缓冲区，包含寄存器地址以及数据或占位字节。
 * @param rx 接收缓冲区，容量至少为 length 字节。
 * @param length 本次传输的总字节数。
 * @return HAL 传输成功时返回 BMI088_OK，超时返回 BMI088_TIMEOUT，其余总线错误返回 BMI088_SPI_ERROR。
 */
static BMI088_Status transfer(Sensor sensor, uint8_t *tx, uint8_t *rx, uint16_t length, uint32_t timeout)
{
    HAL_StatusTypeDef result = Drv_SPI_Transfer(&devices[sensor], tx, rx, length, timeout);
    if (result == HAL_TIMEOUT) return BMI088_TIMEOUT;
    return result == HAL_OK ? BMI088_OK : BMI088_SPI_ERROR;
}

/**
 * @brief 从指定寄存器开始连续读取数据。
 * @param sensor 目标传感器。
 * @param reg 起始寄存器地址。
 * @param data 接收有效数据的缓冲区。
 * @param count 有效数据字节数；当前内部调用不超过 XYZ_BYTES，即 6 字节。
 * @return SPI 传输状态；失败时不修改 data。
 * @note 地址、加速度计所需的额外占位字节和有效数据在同一次片选期间传输。
 */
static BMI088_Status read_window(Sensor sensor, uint8_t reg, uint8_t *data, uint8_t count,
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
    BMI088_Status status = transfer(sensor, tx, rx, offset + count, budget - elapsed);
    if (status == BMI088_OK) {
        /* 去掉无效前缀，只向调用者复制有效寄存器数据。 */
        memcpy(data, rx + offset, count);
    }
    return status;
}

/**
 * @brief 写入单个配置寄存器，并留出相邻写操作之间的等待时间。
 * @param sensor 目标传感器。
 * @param reg 寄存器地址，写操作保持地址最高位为 0。
 * @param value 要写入的寄存器值。
 * @return 本次 SPI 传输状态。
 */
static BMI088_Status write_register(Sensor sensor, uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg, value}; /* 先发送寄存器地址，再发送配置值。 */
    uint8_t rx[2]; /* 全双工接口仍需接收缓冲区，写操作不使用其内容。 */
    BMI088_Status status = transfer(sensor, tx, rx, sizeof(tx), SPI_TIMEOUT_MS);
    HAL_Delay(2); /* 等待写操作生效，也覆盖挂起模式下的写入间隔要求。 */
    return status;
}

/** @brief 分别检查两个传感器的芯片标识，通信失败或标识不符时立即返回。 */
static BMI088_Status check_chip_ids(uint32_t start, uint32_t budget)
{
    uint8_t id;
    BMI088_Status status = read_window(ACCEL, CHIP_ID, &id, 1, start, budget);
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

/** @brief 完成加速度计 SPI 接口选择，然后验证两个传感器是否正常响应。 */
static BMI088_Status probe(void)
{
    /* 首次传输结束并释放加速度计片选 CSB1 后，完成其 SPI 模式选择。
     * 此次读取结果只作占位，等待后再正式检查芯片标识。 */
    uint8_t dummy;
    BMI088_Status status = read_window(ACCEL, CHIP_ID, &dummy, 1, HAL_GetTick(), SPI_TIMEOUT_MS);
    if (status != BMI088_OK) {
        return status;
    }
    HAL_Delay(1);
    return check_chip_ids(HAL_GetTick(), SPI_TIMEOUT_MS);
}

/** @brief 按“探测、软复位、重新探测、配置并回读校验”的顺序初始化。 */
BMI088_Status BMI088_Init(void)
{
    /* 每项包含目标传感器、寄存器地址、配置值和有效位掩码。
     * 回读时只比较掩码选中的位，避免未参与配置的位影响校验。 */
    static const struct {
        Sensor sensor;
        uint8_t reg, value, mask;
    } settings[] = {
        {ACCEL, ACC_PWR_CONF,  0x00, 0x03}, /* 加速度计进入工作模式。 */
        {ACCEL, ACC_PWR_CTRL,  0x04, 0x04}, /* 使能加速度测量。 */
        {ACCEL, ACC_CONF,      0xAA, 0xFF}, /* 输出数据率 400 Hz，普通带宽模式。 */
        {ACCEL, ACC_RANGE,     0x01, 0x03}, /* 加速度量程 ±6 g。 */
        {GYRO, GYRO_RANGE,     0x00, 0x07}, /* 角速度量程 ±2000 °/s。 */
        {GYRO, GYRO_BANDWIDTH, 0x03, 0x07}  /* 输出数据率 400 Hz，带宽 47 Hz。 */
    };

    /* 重新初始化时先撤销就绪状态，防止失败后继续按已初始化处理。 */
    initialized = false;
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U) {
        return BMI088_INVALID_ARGUMENT;
    }
    HAL_Delay(50); /* 等待上电稳定，陀螺仪启动可能需要 30 ms。 */
    BMI088_Status status = probe();
    if (status != BMI088_OK) {
        return status;
    }
    /* 分别复位两个传感器，消除此前运行留下的配置。 */
    status = write_register(ACCEL, ACC_SOFTRESET, RESET_CMD);
    if (status != BMI088_OK) {
        return status;
    }
    status = write_register(GYRO, GYRO_SOFTRESET, RESET_CMD);
    if (status != BMI088_OK) {
        return status;
    }
    HAL_Delay(50); /* 等待软复位结束及器件重新启动。 */
    status = probe(); /* 软复位也会重置加速度计接口选择，因此需要重新探测。 */
    if (status != BMI088_OK) {
        return status;
    }
    /* 逐项写入并回读校验；任一步失败都保留未初始化状态。 */
    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) {
        uint8_t actual;
        status = write_register(settings[i].sensor, settings[i].reg, settings[i].value);
        if (status != BMI088_OK) {
            return status;
        }
        status = read_window(settings[i].sensor, settings[i].reg, &actual, 1, HAL_GetTick(), SPI_TIMEOUT_MS);
        if (status != BMI088_OK) {
            return status;
        }
        /* 只检查配置表中掩码指定的有效位是否与目标值一致。 */
        if ((actual & settings[i].mask) != settings[i].value) {
            return BMI088_CONFIG_ERROR;
        }
    }
    HAL_Delay(10); /* 等待首次测量数据写入输出寄存器。 */
    initialized = true;
    return BMI088_OK;
}

/**
 * @brief 将低字节在前的两字节轴数据还原为带符号整数。
 * @param data 指向某一轴的低字节，后一个字节为高字节。
 * @return 取值范围为 -32768～32767 的原始采样值，以 int32_t 返回。
 */
static int32_t signed_axis(const uint8_t *data)
{
    /* 先按无符号数拼接，再对最高位为 1 的值减去 65536，完成补码符号扩展。 */
    int32_t value = data[0] | ((int32_t)data[1] << 8);
    return (value >= 32768) ? value - 65536 : value;
}

static BMI088_Status read_temperature(float *value, uint32_t start, uint32_t budget)
{
    uint8_t bytes[2];
    BMI088_Status status = read_window(ACCEL, ACC_TEMP_MSB, bytes, sizeof(bytes), start, budget);
    if (status != BMI088_OK) {
        return status;
    }
    int32_t raw = ((int32_t)bytes[0] << 3) | (bytes[1] >> 5);
    if (raw >= 1024) {
        raw -= 2048;
    }
    *value = bytes[0] == 0x80U ? NAN : 23.0f + (float)raw * 0.125f;
    return BMI088_OK;
}

BMI088_Status BMI088_ReadTemperature(float *temperature_c)
{
    if (temperature_c == NULL || __get_IPSR() != 0U || __get_PRIMASK() != 0U) {
        return BMI088_INVALID_ARGUMENT;
    }
    if (!initialized) {
        return BMI088_NOT_INITIALIZED;
    }

    /* SPI 断开也可能读到全零；验证提供温度的加速度计，再发布结果。 */
    uint32_t start = HAL_GetTick();
    uint8_t id;
    BMI088_Status status = read_window(ACCEL, CHIP_ID, &id, 1U, start, SPI_TIMEOUT_MS);
    if (status != BMI088_OK) {
        return status;
    }
    if (id != 0x1E) {
        return BMI088_ACC_ID_ERROR;
    }
    float measured;
    status = read_temperature(&measured, start, SPI_TIMEOUT_MS);
    if (status != BMI088_OK) {
        return status;
    }
    if (HAL_GetTick() - start >= SPI_TIMEOUT_MS) {
        return BMI088_TIMEOUT;
    }
    if (!isfinite(measured)) {
        return BMI088_TEMP_INVALID;
    }
    *temperature_c = measured;
    return BMI088_OK;
}

/** @brief 先完整读取到局部缓冲区，全部成功后再换算并写入调用者的采样结构体。 */
BMI088_Status BMI088_Read(BMI088_Sample *sample)
{
    return BMI088_Read_Timed(sample, SPI_TIMEOUT_MS);
}

BMI088_Status BMI088_Read_Timed(BMI088_Sample *sample, uint32_t budget_ms)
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
    BMI088_Status status = check_chip_ids(start, budget_ms);
    if (status != BMI088_OK) {
        return status;
    }
    /* 从各自的 X 轴低字节开始连续读取 X、Y、Z 三轴数据。 */
    status = read_window(ACCEL, ACC_X_LSB, accel, sizeof(accel), start, budget_ms);
    if (status != BMI088_OK) {
        return status;
    }
    status = read_window(GYRO, GYRO_X_LSB, gyro, sizeof(gyro), start, budget_ms);
    if (status != BMI088_OK) {
        return status;
    }
    /* 温度寄存器位于加速度计中，高字节在前，与三轴数据字节序不同。 */
    status = read_temperature(&temperature, start, budget_ms);
    if (status != BMI088_OK) {
        return status;
    }

    /* 以下比例系数必须与初始化时选择的量程一致。
     * 加速度：原始值 / 32768 × 6 g × 9.80665，得到 m/s²。
     * 角速度：原始值 / 32768 × 2000 °/s × π/180，得到 rad/s。 */
    uint32_t finished = HAL_GetTick();
    if (finished - start >= budget_ms) return BMI088_TIMEOUT;
    sample->read_complete_ms = finished;
    for (size_t axis = 0; axis < 3; ++axis) {
        sample->accel_m_s2[axis] = signed_axis(&accel[2 * axis]) * (6.0f * 9.80665f / 32768.0f);
        sample->gyro_rad_s[axis] = signed_axis(&gyro[2 * axis]) * (2000.0f * 0.01745329252f / 32768.0f);
    }
    sample->temperature_c = temperature;
    return BMI088_OK;
}
