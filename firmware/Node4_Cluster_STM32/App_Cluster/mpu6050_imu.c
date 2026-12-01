/**
 * @file    mpu6050_imu.c
 */
#include "mpu6050_imu.h"
#include "i2c_bus.h"
#include "node4_config.h"

#define REG_SMPLRT_DIV      0x19U
#define REG_CONFIG          0x1AU
#define REG_GYRO_CONFIG     0x1BU
#define REG_ACCEL_CONFIG    0x1CU
#define REG_ACCEL_CONFIG2   0x1DU   /* Chi co tren MPU-6500 / 9250 / 9255 */
#define REG_INT_PIN_CFG     0x37U
#define REG_INT_ENABLE      0x38U
#define REG_ACCEL_XOUT_H    0x3BU
#define REG_PWR_MGMT_1      0x6BU
#define REG_WHO_AM_I        0x75U

#define VAL_RESET           0x80U
#define VAL_CLK_PLL_XGYRO   0x01U
#define VAL_DLPF_94HZ       0x02U
#define VAL_ACCEL_DLPF_99HZ 0x02U   /* ACCEL_CONFIG2: loc gia toc ~99 Hz (giong MPU-6050) */
#define VAL_GYRO_500DPS     0x08U
#define VAL_ACCEL_8G        0x10U
#define VAL_INT_RD_CLEAR    0x10U   /* INT muc cao, push-pull, xung 50 us, xoa khi doc */
#define VAL_DATA_RDY_EN     0x01U

#define I2C_TIMEOUT_MS      5U

static uint8_t s_who_am_i;
static uint8_t s_addr = MPU6050_ADDR;

static bool who_am_i_known(uint8_t v)
{
    /* 0x68: MPU-6050. 0x70: MPU-6500. 0x71: MPU-9250. 0x73: MPU-9255.
     * 0x72 / 0x98: chip "clone". Thanh ghi gia toc / gyro (0x19..0x48) giong nhau. */
    return (v == 0x68U) || (v == 0x70U) || (v == 0x71U) || (v == 0x72U) ||
           (v == 0x73U) || (v == 0x98U);
}

/* Ho MPU-6500 / 9250 / 9255 co bo loc gia toc rieng (ACCEL_CONFIG2) */
static bool is_mpu6500_family(uint8_t v)
{
    return (v != 0x68U);
}

uint8_t mpu6050_who_am_i(void)
{
    return s_who_am_i;
}

bool mpu6050_init(void)
{
    uint8_t v = 0U;

    /* Thu dia chi 0x68 (AD0 = 0) roi 0x69 (AD0 = 1, mot so module GY-9250 de san) */
    s_addr = MPU6050_ADDR;
    if (!i2c_bus_mem_read(s_addr, REG_WHO_AM_I, &v, 1U, I2C_TIMEOUT_MS))
    {
        s_addr = MPU6050_ADDR_ALT;
        if (!i2c_bus_mem_read(s_addr, REG_WHO_AM_I, &v, 1U, I2C_TIMEOUT_MS)) { return false; }
    }
    s_who_am_i = v;
    if (!who_am_i_known(v)) { return false; }

    if (!i2c_bus_mem_write(s_addr, REG_PWR_MGMT_1, VAL_RESET, I2C_TIMEOUT_MS)) { return false; }
    HAL_Delay(100U);
    if (!i2c_bus_mem_write(s_addr, REG_PWR_MGMT_1, VAL_CLK_PLL_XGYRO, I2C_TIMEOUT_MS)) { return false; }
    HAL_Delay(10U);

    /* Khi bat DLPF, tan so goc la 1 kHz: Fs = 1000 / (1 + SMPLRT_DIV) */
    uint8_t div = (uint8_t)((1000U / CFG_IMU_SAMPLE_HZ) - 1U);

    bool ok = true;
    ok = ok && i2c_bus_mem_write(s_addr, REG_SMPLRT_DIV,   div,              I2C_TIMEOUT_MS);
    ok = ok && i2c_bus_mem_write(s_addr, REG_CONFIG,       VAL_DLPF_94HZ,    I2C_TIMEOUT_MS);
    ok = ok && i2c_bus_mem_write(s_addr, REG_GYRO_CONFIG,  VAL_GYRO_500DPS,  I2C_TIMEOUT_MS);
    ok = ok && i2c_bus_mem_write(s_addr, REG_ACCEL_CONFIG, VAL_ACCEL_8G,     I2C_TIMEOUT_MS);
    if (is_mpu6500_family(s_who_am_i))
    {
        /* MPU-6500/9250/9255: CONFIG chi loc gyro, gia toc loc o thanh ghi rieng */
        ok = ok && i2c_bus_mem_write(s_addr, REG_ACCEL_CONFIG2, VAL_ACCEL_DLPF_99HZ, I2C_TIMEOUT_MS);
    }
    ok = ok && i2c_bus_mem_write(s_addr, REG_INT_PIN_CFG,  VAL_INT_RD_CLEAR, I2C_TIMEOUT_MS);
    ok = ok && i2c_bus_mem_write(s_addr, REG_INT_ENABLE,   VAL_DATA_RDY_EN,  I2C_TIMEOUT_MS);
    if (!ok) { return false; }

    /* Doc lai 1 thanh ghi de chac chan cau hinh da vao chip */
    if (!i2c_bus_mem_read(s_addr, REG_ACCEL_CONFIG, &v, 1U, I2C_TIMEOUT_MS)) { return false; }
    return (v & 0x18U) == VAL_ACCEL_8G;
}

bool mpu6050_read(mpu6050_raw_t *out)
{
    uint8_t b[14];
    if (!i2c_bus_mem_read(s_addr, REG_ACCEL_XOUT_H, b, sizeof(b), I2C_TIMEOUT_MS))
    {
        return false;
    }
    /* Du lieu MPU la big-endian (byte cao truoc) */
    out->acc[0]  = (int16_t)(((uint16_t)b[0]  << 8) | b[1]);
    out->acc[1]  = (int16_t)(((uint16_t)b[2]  << 8) | b[3]);
    out->acc[2]  = (int16_t)(((uint16_t)b[4]  << 8) | b[5]);
    out->temp    = (int16_t)(((uint16_t)b[6]  << 8) | b[7]);
    out->gyro[0] = (int16_t)(((uint16_t)b[8]  << 8) | b[9]);
    out->gyro[1] = (int16_t)(((uint16_t)b[10] << 8) | b[11]);
    out->gyro[2] = (int16_t)(((uint16_t)b[12] << 8) | b[13]);
    return true;
}
