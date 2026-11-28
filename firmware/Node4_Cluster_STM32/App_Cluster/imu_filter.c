/**
 * @file    imu_filter.c
 */
#include "imu_filter.h"
#include "node4_config.h"
#include <math.h>
#include <string.h>

#define RAD2DEG     57.29577951f

static float axis_pick(const int16_t v[3], int axis, int sign, float scale)
{
    return (float)sign * (float)v[axis] / scale;
}

void imu_map_axes(const int16_t raw_acc[3], const int16_t raw_gyro[3],
                  float acc_lsb_per_g, float gyro_lsb_per_dps,
                  vec3f_t *acc_g, vec3f_t *gyro_dps)
{
    acc_g->fwd  = axis_pick(raw_acc, CFG_IMU_FWD_AXIS,  CFG_IMU_FWD_SIGN,  acc_lsb_per_g);
    acc_g->left = axis_pick(raw_acc, CFG_IMU_LEFT_AXIS, CFG_IMU_LEFT_SIGN, acc_lsb_per_g);
    acc_g->up   = axis_pick(raw_acc, CFG_IMU_UP_AXIS,   CFG_IMU_UP_SIGN,   acc_lsb_per_g);

    gyro_dps->fwd  = axis_pick(raw_gyro, CFG_IMU_FWD_AXIS,  CFG_IMU_FWD_SIGN,  gyro_lsb_per_dps);
    gyro_dps->left = axis_pick(raw_gyro, CFG_IMU_LEFT_AXIS, CFG_IMU_LEFT_SIGN, gyro_lsb_per_dps);
    gyro_dps->up   = axis_pick(raw_gyro, CFG_IMU_UP_AXIS,   CFG_IMU_UP_SIGN,   gyro_lsb_per_dps);
}

void imu_filter_init(imu_filter_t *f)
{
    memset(f, 0, sizeof(*f));
    f->cal_state        = IMU_CAL_RUNNING;
    f->cal_target       = (uint16_t)CFG_IMU_CAL_SAMPLES;
    f->cal_max_ms       = CFG_IMU_CAL_MAX_MS;
    f->cal_still_dps    = CFG_IMU_CAL_STILL_DPS;
    f->alpha            = CFG_PITCH_ALPHA;
    f->acc_trust_band_g = CFG_ACC_TRUST_BAND_G;
    f->yaw_deadband_dps = CFG_YAW_DEADBAND_DPS;
}

imu_cal_state_t imu_filter_calibrate(imu_filter_t *f, const vec3f_t *gyro_dps, uint32_t dt_ms)
{
    if (f->cal_state != IMU_CAL_RUNNING)
    {
        return f->cal_state;
    }

    f->cal_elapsed_ms += dt_ms;

    /* Xe dang bi rung / di chuyen -> bo mau, dem lai tu dau */
    if ((fabsf(gyro_dps->fwd)  > f->cal_still_dps) ||
        (fabsf(gyro_dps->left) > f->cal_still_dps) ||
        (fabsf(gyro_dps->up)   > f->cal_still_dps))
    {
        f->cal_count = 0U;
        memset(&f->cal_sum, 0, sizeof(f->cal_sum));
    }
    else
    {
        f->cal_sum.fwd  += gyro_dps->fwd;
        f->cal_sum.left += gyro_dps->left;
        f->cal_sum.up   += gyro_dps->up;
        f->cal_count++;
    }

    if (f->cal_count >= f->cal_target)
    {
        float n = (float)f->cal_count;
        f->gyro_bias.fwd  = f->cal_sum.fwd  / n;
        f->gyro_bias.left = f->cal_sum.left / n;
        f->gyro_bias.up   = f->cal_sum.up   / n;
        f->cal_state = IMU_CAL_DONE;
    }
    else if (f->cal_elapsed_ms >= f->cal_max_ms)
    {
        memset(&f->gyro_bias, 0, sizeof(f->gyro_bias));
        f->cal_state = IMU_CAL_SKIPPED;
    }
    return f->cal_state;
}

float imu_pitch_from_acc(const vec3f_t *acc_g)
{
    float horiz = sqrtf((acc_g->left * acc_g->left) + (acc_g->up * acc_g->up));
    return atan2f(acc_g->fwd, horiz) * RAD2DEG;
}

float imu_wrap_deg(float deg)
{
    while (deg >= 180.0f) { deg -= 360.0f; }
    while (deg < -180.0f) { deg += 360.0f; }
    return deg;
}

void imu_filter_update(imu_filter_t *f, const vec3f_t *acc_g, const vec3f_t *gyro_dps, float dt_s)
{
    /* Bo bias gyro */
    float rate_left = gyro_dps->left - f->gyro_bias.left;
    float rate_up   = gyro_dps->up   - f->gyro_bias.up;

    /* Ngoc dau len = quay AM quanh truc LEFT (quy tac ban tay phai) */
    f->pitch_rate_dps = -rate_left;
    f->yaw_rate_dps   = rate_up;

    float acc_norm   = sqrtf((acc_g->fwd * acc_g->fwd) + (acc_g->left * acc_g->left) +
                             (acc_g->up * acc_g->up));
    bool  acc_usable = fabsf(acc_norm - 1.0f) <= f->acc_trust_band_g;

    if (!f->initialized)
    {
        f->pitch_deg   = acc_usable ? imu_pitch_from_acc(acc_g) : 0.0f;
        f->yaw_deg     = 0.0f;
        f->initialized = true;
        return;
    }

    /* Bo loc bu: gyro cho dap ung nhanh, gia toc ke keo ve dung goc tuyet doi.
     * Khi xe tang/giam toc manh (|a| != 1g) thi chi dung gyro. */
    float pitch_gyro = f->pitch_deg + (f->pitch_rate_dps * dt_s);
    if (acc_usable)
    {
        f->pitch_deg = (f->alpha * pitch_gyro) + ((1.0f - f->alpha) * imu_pitch_from_acc(acc_g));
    }
    else
    {
        f->pitch_deg = pitch_gyro;
    }

    /* Yaw: chi tich phan gyro (khong co tu ke) -> co troi cham, du cho quay 90 do */
    if (fabsf(f->yaw_rate_dps) >= f->yaw_deadband_dps)
    {
        f->yaw_deg = imu_wrap_deg(f->yaw_deg + (f->yaw_rate_dps * dt_s));
    }
}
