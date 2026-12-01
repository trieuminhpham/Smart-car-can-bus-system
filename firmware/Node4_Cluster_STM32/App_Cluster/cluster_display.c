/**
 * @file    cluster_display.c
 * @brief   Xem cluster_display.h.
 * @note    Chi dung printf so nguyen (khong %f) -> khong can them thu vien float cua newlib-nano.
 */
#include "cluster_display.h"
#include <stdio.h>
#include <string.h>

#define LINE_SZ     (LCD_COLS + 1U)     /* 20 ky tu + '\0' */
#define LINE16_SZ   17U                 /* 16 ky tu + '\0' */

/*===========================================================
 * Dinh dang so
 *===========================================================*/
static int32_t round_x10(float v)
{
    float x = v * 10.0f;
    return (int32_t)(x + ((x >= 0.0f) ? 0.5f : -0.5f));
}

/* So x10 dang "dd.d", kep trong [0, 99.9] */
static void fmt_x10_unsigned(char *buf, size_t n, int32_t v10)
{
    if (v10 < 0)   { v10 = 0; }
    if (v10 > 999) { v10 = 999; }
    unsigned u = (unsigned)v10;
    (void)snprintf(buf, n, "%2u.%1u", (u / 10U) % 100U, u % 10U);
}

/* "P:+12.5" / "P:CAL" / "P:ERR" */
static void fmt_pitch(const vehicle_state_t *vs, char *b, size_t n)
{
    char num[16];
    if (vs->imu_calibrating)  { (void)snprintf(b, n, "P:CAL"); }
    else if (!vs->imu_ok)     { (void)snprintf(b, n, "P:ERR"); }
    else
    {
        int32_t p10 = round_x10(vs->pitch_deg);
        fmt_x10_unsigned(num, sizeof(num), (p10 < 0) ? -p10 : p10);
        (void)snprintf(b, n, "P:%c%.4s", (p10 < 0) ? '-' : '+', num);
    }
}

/* "Y:+090" / "Y:---" */
static void fmt_yaw(const vehicle_state_t *vs, char *b, size_t n)
{
    if (vs->imu_ok && !vs->imu_calibrating)
    {
        int32_t y = (int32_t)(vs->yaw_deg + ((vs->yaw_deg >= 0.0f) ? 0.5f : -0.5f));
        unsigned ay = (unsigned)((y < 0) ? -y : y);
        if (ay > 180U) { ay = 180U; }
        (void)snprintf(b, n, "Y:%c%03u", (y < 0) ? '-' : '+', ay);
    }
    else
    {
        (void)snprintf(b, n, "Y:---");
    }
}

/* Toc do co dau "%4d" khi hop le, nguoc lai "  --" */
static void fmt_speed(const vehicle_state_t *vs, uint32_t now_ms, char *b, size_t n)
{
    if (vehicle_state_speed_valid(vs, now_ms))
    {
        int v = (int)vs->speed_cms;
        if (v > 9999) { v = 9999; }
        if (v < -999) { v = -999; }
        (void)snprintf(b, n, "%4d", v);
    }
    else
    {
        (void)snprintf(b, n, "  --");
    }
}

/*===========================================================
 * Trang thai ECU (0x210) va heartbeat
 *===========================================================*/
static const char *ecu_mode_long(const vehicle_state_t *vs, uint32_t now_ms)
{
    if (!vehicle_state_ecu_fresh(vs, now_ms)) { return "------"; }
    switch (vs->ecu.mode)
    {
        case DRIVE_MODE_MANUAL:   return "MANUAL";
        case DRIVE_MODE_CRUISE:   return "CRUISE";
        case DRIVE_MODE_AUTO_MAP: return "AUTO";
        default:                  return "MODE?";
    }
}

static const char *ecu_mode_short(const vehicle_state_t *vs, uint32_t now_ms)
{
    if (!vehicle_state_ecu_fresh(vs, now_ms)) { return "--"; }
    switch (vs->ecu.mode)
    {
        case DRIVE_MODE_MANUAL:   return "MN";
        case DRIVE_MODE_CRUISE:   return "CR";
        case DRIVE_MODE_AUTO_MAP: return "AU";
        default:                  return "??";
    }
}

static const char *ecu_state_str(const vehicle_state_t *vs, uint32_t now_ms)
{
    if (!vehicle_state_ecu_fresh(vs, now_ms)) { return "----"; }
    switch (vs->ecu.state)
    {
        case ECU_STATE_INIT:     return "INIT";
        case ECU_STATE_IDLE:     return "IDLE";
        case ECU_STATE_RUN:      return "RUN";
        case ECU_STATE_AEB:      return "AEB";
        case ECU_STATE_FAILSAFE: return "FAIL";
        case ECU_STATE_CRASH:    return "CRSH";
        default:                 return "????";
    }
}

static char hb_char(hb_state_t st, char digit)
{
    switch (st)
    {
        case HB_OK:      return digit;
        case HB_FAULT:   return 'E';
        case HB_OFFLINE: return '.';
        default:         return '?';
    }
}

static char self_char(const vehicle_state_t *vs)
{
    if (vs->imu_calibrating) { return 'C'; }
    return vs->imu_ok ? '4' : 'E';
}

static const char *hb_code(hb_state_t s)
{
    switch (s)
    {
        case HB_OK:      return "OK";
        case HB_FAULT:   return "ER";
        case HB_OFFLINE: return "OF";
        default:         return "--";
    }
}

/*===========================================================
 * Canh bao (uu tien tu tren xuong). Tra ve false neu khong co.
 *===========================================================*/
static bool fmt_alert(const vehicle_state_t *vs, uint32_t now_ms, char *out, size_t n, bool wide)
{
    char num[16];
    char dist[8];

    if (vs->crash_latched)
    {
        fmt_x10_unsigned(num, sizeof(num), round_x10(vs->crash_peak_g));
        const char *g = (num[0] == ' ') ? &num[1] : num;       /* " 2.5" -> "2.5" */
        (void)snprintf(out, n, wide ? "!!CRASH IMPACT-%.4sg" : "!! CRASH -%.4sg", g);
        return true;
    }
    if (vs->aeb_active)
    {
        if (vs->aeb_distance_cm == ICD_DIST_INVALID) { (void)snprintf(dist, sizeof(dist), "---"); }
        else { (void)snprintf(dist, sizeof(dist), "%3u", (unsigned)vs->aeb_distance_cm); }
        (void)snprintf(out, n, wide ? "!! AEB ACTIVE %.3scm" : "!! AEB    %.3scm", dist);
        return true;
    }
    if (vs->can_state == VS_CAN_BUS_OFF)
    {
        (void)snprintf(out, n, "!! CAN BUS-OFF");
        return true;
    }
    if (vs->can_state == VS_CAN_WARNING)
    {
        (void)snprintf(out, n, "CAN ERR: NO ACK?");
        return true;
    }
    if (vehicle_state_ecu_fresh(vs, now_ms) && (vs->ecu.state == ECU_STATE_FAILSAFE))
    {
        (void)snprintf(out, n, wide ? "!! ECU FAILSAFE r%3u" : "ECU FAILSAFE%4u", (unsigned)vs->ecu.stop_reason);
        return true;
    }
    return false;
}

/*===========================================================
 * LCD 2004 (20 x 4)
 *===========================================================*/
void cluster_display_render(const vehicle_state_t *vs, uint32_t now_ms, cluster_lines_t out)
{
    char spd[8];
    char pb[16];
    char yb[16];

    fmt_speed(vs, now_ms, spd, sizeof(spd));
    (void)snprintf(out[0], LINE_SZ, "%-6.6s %-4.4s %.4scm/s",
                   ecu_mode_long(vs, now_ms), ecu_state_str(vs, now_ms), spd);

    fmt_pitch(vs, pb, sizeof(pb));
    fmt_yaw(vs, yb, sizeof(yb));
    (void)snprintf(out[1], LINE_SZ, "%.7s  %.6s", pb, yb);

    if (!fmt_alert(vs, now_ms, out[2], LINE_SZ, true))
    {
        if (vehicle_state_speed_valid(vs, now_ms))
        {
            (void)snprintf(out[2], LINE_SZ, "ODO:%5ucm", (unsigned)vs->odo_cm);
        }
        else
        {
            (void)snprintf(out[2], LINE_SZ, "ODO:  ---cm");
        }
    }

    const char *self = vs->imu_calibrating ? "CA" : (vs->imu_ok ? "OK" : "ER");
    (void)snprintf(out[3], LINE_SZ, "1:%s 2:%s 3:%s 4:%s",
                   hb_code(vs->hb[0]), hb_code(vs->hb[1]), hb_code(vs->hb[2]), self);
}

void cluster_display_splash(cluster_lines_t out)
{
    (void)snprintf(out[0], LINE_SZ, "SMART CAR CAN BUS");
    (void)snprintf(out[1], LINE_SZ, "NODE 4 CLUSTER/BCM");
    (void)snprintf(out[2], LINE_SZ, "IMU CALIB: GIU YEN");
    (void)snprintf(out[3], LINE_SZ, "CAN 500k  ICD v2.1");
}

/*===========================================================
 * LCD 1602 (16 x 2)
 *===========================================================*/
void cluster_display_render_1602(const vehicle_state_t *vs, uint32_t now_ms, cluster_lines_t out)
{
    char spd[8];

    fmt_speed(vs, now_ms, spd, sizeof(spd));
    /* "MN RUN   25 1234" */
    (void)snprintf(out[0], LINE16_SZ, "%-2.2s %-4.4s%.4s %c%c%c%c",
                   ecu_mode_short(vs, now_ms), ecu_state_str(vs, now_ms), spd,
                   hb_char(vs->hb[0], '1'), hb_char(vs->hb[1], '2'),
                   hb_char(vs->hb[2], '3'), self_char(vs));

    if (!fmt_alert(vs, now_ms, out[1], LINE16_SZ, false))
    {
        char pb[16];
        char yb[16];
        fmt_pitch(vs, pb, sizeof(pb));
        fmt_yaw(vs, yb, sizeof(yb));
        (void)snprintf(out[1], LINE16_SZ, "%.7s %.6s", pb, yb);   /* "P:+12.5 Y:+090" */
    }

    out[2][0] = '\0';
    out[3][0] = '\0';
}

void cluster_display_splash_1602(cluster_lines_t out)
{
    (void)snprintf(out[0], LINE16_SZ, "SMART CAR CAN");
    (void)snprintf(out[1], LINE16_SZ, "NODE4 ICD v2.1");
    out[2][0] = '\0';
    out[3][0] = '\0';
}
