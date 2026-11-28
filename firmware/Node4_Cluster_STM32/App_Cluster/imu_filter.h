/**
 * @file    imu_filter.h
 * @brief   Xu ly so lieu MPU-6050: doi truc, hieu chinh bias gyro, bo loc bu Pitch, tich phan Yaw.
 *          Thuan logic, khong phu thuoc HAL.
 *
 * Quy uoc truc XE (he tay phai): FWD = ve dau xe, LEFT = sang trai, UP = len tren.
 *   - Pitch > 0 : dau xe ngoc len (len doc)
 *   - Yaw   > 0 : xe quay sang TRAI (nguoc chieu kim dong ho nhin tu tren xuong)
 */
#ifndef IMU_FILTER_H
#define IMU_FILTER_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float fwd;
    float left;
    float up;
} vec3f_t;

typedef enum {
    IMU_CAL_RUNNING = 0,
    IMU_CAL_DONE,           /* Hieu chinh thanh cong */
    IMU_CAL_SKIPPED         /* Xe rung qua lau -> dung bias = 0 */
} imu_cal_state_t;

typedef struct {
    /* Ket qua */
    float pitch_deg;
    float yaw_deg;          /* Da quan ve [-180, 180) */
    float pitch_rate_dps;
    float yaw_rate_dps;

    /* Noi bo */
    bool            initialized;
    vec3f_t         gyro_bias;
    imu_cal_state_t cal_state;
    uint16_t        cal_count;
    uint16_t        cal_target;
    uint32_t        cal_elapsed_ms;
    uint32_t        cal_max_ms;
    float           cal_still_dps;
    vec3f_t         cal_sum;
    float           alpha;
    float           acc_trust_band_g;
    float           yaw_deadband_dps;
} imu_filter_t;

/** Doi so lieu tho (dem LSB) -> don vi vat ly theo truc xe. Cau hinh truc trong node4_config.h */
void imu_map_axes(const int16_t raw_acc[3], const int16_t raw_gyro[3],
                  float acc_lsb_per_g, float gyro_lsb_per_dps,
                  vec3f_t *acc_g, vec3f_t *gyro_dps);

void imu_filter_init(imu_filter_t *f);

/** Nap 1 mau vao qua trinh hieu chinh bias gyro. Tra ve trang thai hieu chinh. */
imu_cal_state_t imu_filter_calibrate(imu_filter_t *f, const vec3f_t *gyro_dps, uint32_t dt_ms);

/** Cap nhat bo loc voi 1 mau moi (chi goi sau khi hieu chinh xong). */
void imu_filter_update(imu_filter_t *f, const vec3f_t *acc_g, const vec3f_t *gyro_dps, float dt_s);

/** Goc Pitch tinh truc tiep tu gia toc ke (deg) - dung de khoi tao / kiem thu. */
float imu_pitch_from_acc(const vec3f_t *acc_g);

/** Quan goc ve [-180, 180) */
float imu_wrap_deg(float deg);

#endif /* IMU_FILTER_H */
