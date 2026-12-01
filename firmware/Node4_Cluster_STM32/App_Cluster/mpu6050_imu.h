/**
 * @file    mpu6050_imu.h
 * @brief   Driver IMU qua I2C2: MPU-6050, MPU-6500, MPU-9250, MPU-9255 (tu nhan dang qua WHO_AM_I).
 *          (Tren MPU-9250/9255 chi dung gia toc + gyro, khong dung la ban AK8963.)
 *          Cau hinh: +-8 g (du dai do va cham 2.5 g), +-500 deg/s,
 *          DLPF ~94 Hz, lay mau CFG_IMU_SAMPLE_HZ, chan INT bao "data ready".
 */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include <stdbool.h>

#define MPU6050_ADDR                0x68U   /* AD0 = 0 (mac dinh module GY-521 / GY-9250) */
#define MPU6050_ADDR_ALT            0x69U   /* AD0 = 1 */
#define MPU6050_ACCEL_LSB_PER_G     4096.0f /* +-8 g   */
#define MPU6050_GYRO_LSB_PER_DPS    65.5f   /* +-500 dps */

typedef struct {
    int16_t acc[3];     /* X, Y, Z (truc cam bien) */
    int16_t temp;
    int16_t gyro[3];
} mpu6050_raw_t;

/** Reset + cau hinh. false neu khong thay chip hoac WHO_AM_I la. */
bool    mpu6050_init(void);

/** Doc 14 byte gia toc / nhiet do / gyro (~1.6 ms o I2C 100 kHz) */
bool    mpu6050_read(mpu6050_raw_t *out);

/** WHO_AM_I: 0x68 MPU-6050, 0x70 MPU-6500, 0x71 MPU-9250, 0x73 MPU-9255 */
uint8_t mpu6050_who_am_i(void);

#endif /* MPU6050_H */
