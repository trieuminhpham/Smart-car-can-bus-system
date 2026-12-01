/**
 * @file    cluster_display.c
 * @note    Chi dung printf so nguyen (khong %f) -> khong can them thu vien float cua newlib-nano.
 */
#include "cluster_display.h"
#include "node4_config.h"
#include <stdio.h>
#include <string.h>

#define LINE_SZ     (LCD_COLS + 1U)

static int32_t round_x10(float v)
{
    float x = v * 10.0f;
    return (int32_t)(x + ((x >= 0.0f) ? 0.5f : -0.5f));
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

static void line_mode_speed(const vehicle_state_t *vs, uint32_t now_ms, char *out)
{
    char mode[8];

    if (vs->mode == (uint8_t)DRIVE_MODE_MANUAL)     /* Cung la mac dinh khi chua nhan 0x120 */
    {
        (void)snprintf(mode, sizeof(mode), "MANUAL");
    }
    else if (vs->mode == (uint8_t)DRIVE_MODE_CRUISE)
    {
        if (vs->cruise_known && vs->cruise_enabled)
        {
            (void)snprintf(mode, sizeof(mode), "CRU>%u", (unsigned)(vs->cruise_speed_cms % 1000U));
        }
        else
        {
            (void)snprintf(mode, sizeof(mode), "CRUISE");
        }
    }
    else if (vs->mode == (uint8_t)DRIVE_MODE_AUTO_MAP)
    {
        (void)snprintf(mode, sizeof(mode), "MAP R%u", (unsigned)(vs->route_id % 10U));
    }
    else
    {
        (void)snprintf(mode, sizeof(mode), "MODE ?");
    }

    if (vehicle_state_odo_fresh(vs, now_ms))
    {
        int v = (int)vs->speed_cms;
        if (v > 9999)  { v = 9999; }
        if (v < -999)  { v = -999; }
        (void)snprintf(out, LINE_SZ, "%-7s V:%4dcm/s", mode, v);
    }
    else
    {
        (void)snprintf(out, LINE_SZ, "%-7s V:  --cm/s", mode);
    }
}

/* Ghi so x10 dang "dd.d" (2 chu so nguyen, 1 chu so thap phan), kep trong [0, 99.9] */
static void fmt_x10_unsigned(char *buf, size_t n, int32_t v10)
{
    if (v10 < 0)   { v10 = 0; }
    if (v10 > 999) { v10 = 999; }
    unsigned u = (unsigned)v10;
    (void)snprintf(buf, n, "%2u.%1u", (u / 10U) % 100U, u % 10U);
}

static void line_batt_pitch(const vehicle_state_t *vs, char *out)
{
    char batt[24];
    char pitch[16];
    char num[16];

    if (vs->batt_valid)
    {
        fmt_x10_unsigned(num, sizeof(num), round_x10(vs->batt_v));
        (void)snprintf(batt, sizeof(batt), "B:%.4sV %3u%%", num, (unsigned)(vs->batt_pct % 101U));
    }
    else
    {
        (void)snprintf(batt, sizeof(batt), "B:--.-V  --%%");
    }

    if (vs->imu_calibrating)
    {
        (void)snprintf(pitch, sizeof(pitch), "P:CAL..");
    }
    else if (!vs->imu_ok)
    {
        (void)snprintf(pitch, sizeof(pitch), "P: ERR ");
    }
    else
    {
        int32_t p10 = round_x10(vs->pitch_deg);
        char    sign = (p10 < 0) ? '-' : '+';
        fmt_x10_unsigned(num, sizeof(num), (p10 < 0) ? -p10 : p10);
        (void)snprintf(pitch, sizeof(pitch), "P:%c%.4s", sign, num);
    }

    if (vs->batt_enabled)
    {
        (void)snprintf(out, LINE_SZ, "%.12s %.7s", batt, pitch);
    }
    else
    {
        (void)snprintf(out, LINE_SZ, "Goc doc %.7s", pitch);         /* Khong dung pin */
    }
}

static void line_info_or_alert(const vehicle_state_t *vs, uint32_t now_ms, char *out)
{
    char num[16];

    if (vs->crash_latched)
    {
        fmt_x10_unsigned(num, sizeof(num), round_x10(vs->crash_peak_g));
        (void)snprintf(out, LINE_SZ, "!!CRASH IMPACT%.4sg", num);
        return;
    }
    if (vs->aeb_active)
    {
        (void)snprintf(out, LINE_SZ, "!! AEB ACTIVE %3ucm", (unsigned)vs->aeb_distance_cm);
        return;
    }
    if (vs->can_state == VS_CAN_BUS_OFF)
    {
        (void)snprintf(out, LINE_SZ, "!! CAN BUS-OFF !!");
        return;
    }
    if (vs->can_state == VS_CAN_WARNING)
    {
        (void)snprintf(out, LINE_SZ, "CAN ERR: NO ACK?");
        return;
    }
    if (vs->batt_low)
    {
        (void)snprintf(out, LINE_SZ, "!! LOW BATTERY !!");
        return;
    }

    char odo[16];
    char yaw[16];
    if (vehicle_state_odo_fresh(vs, now_ms))
    {
        (void)snprintf(odo, sizeof(odo), "ODO:%5ucm", (unsigned)vs->odo_cm);
    }
    else
    {
        (void)snprintf(odo, sizeof(odo), "ODO:  ---cm");
    }

    if (vs->imu_ok && !vs->imu_calibrating)
    {
        int32_t y = (int32_t)(vs->yaw_deg + ((vs->yaw_deg >= 0.0f) ? 0.5f : -0.5f));
        char    sign = (y < 0) ? '-' : '+';
        unsigned a   = (unsigned)((y < 0) ? -y : y);
        if (a > 180U) { a = 180U; }
        (void)snprintf(yaw, sizeof(yaw), "Y:%c%03u", sign, a);
    }
    else
    {
        (void)snprintf(yaw, sizeof(yaw), "Y: ---");
    }

    (void)snprintf(out, LINE_SZ, "%.11s %.6s", odo, yaw);
}

static void line_heartbeat(const vehicle_state_t *vs, char *out)
{
    const char *self;
    if (vs->imu_calibrating)  { self = "CA"; }
    else if (!vs->imu_ok)     { self = "ER"; }
    else                      { self = "OK"; }

    (void)snprintf(out, LINE_SZ, "1:%s 2:%s 3:%s 4:%s",
                   hb_code(vs->hb[0]), hb_code(vs->hb[1]), hb_code(vs->hb[2]), self);
}

void cluster_display_render(const vehicle_state_t *vs, uint32_t now_ms, cluster_lines_t out)
{
    line_mode_speed(vs, now_ms, out[0]);
    line_batt_pitch(vs, out[1]);
    line_info_or_alert(vs, now_ms, out[2]);
    line_heartbeat(vs, out[3]);
}

void cluster_display_splash(cluster_lines_t out)
{
    (void)snprintf(out[0], LINE_SZ, "SMART CAR CAN BUS");
    (void)snprintf(out[1], LINE_SZ, "NODE 4 CLUSTER/BCM");
    (void)snprintf(out[2], LINE_SZ, "IMU CALIB: GIU YEN");
    (void)snprintf(out[3], LINE_SZ, "CAN 500k  FW 1.0");
}

/*===========================================================
 * LCD 1602 (16 x 2)
 *===========================================================*/
#define LINE16_SZ   17U     /* 16 ky tu + '\0' */

static uint32_t s_page_ms = CFG_LCD_PAGE_MS;    /* 0 = dong 2 co dinh, khong doi trang */

void cluster_display_set_page_ms(uint32_t page_ms)
{
    s_page_ms = page_ms;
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

/* 1 ky tu cho moi node: so cua node = OK, '.' = offline, 'E' = loi, '?' = chua biet */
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

static const char *mode_short(const vehicle_state_t *vs, char *buf, size_t n)
{
    if (vs->mode == (uint8_t)DRIVE_MODE_MANUAL)      { return "MAN"; }
    if (vs->mode == (uint8_t)DRIVE_MODE_CRUISE)      { return "CRU"; }
    if (vs->mode == (uint8_t)DRIVE_MODE_AUTO_MAP)
    {
        (void)snprintf(buf, n, "MP%u", (unsigned)(vs->route_id % 10U));
        return buf;
    }
    return "???";
}

static void row16_mode_speed_batt(const vehicle_state_t *vs, uint32_t now_ms, char *out)
{
    char mbuf[8];
    char spd[8];
    char pct[8];
    const char *mode = mode_short(vs, mbuf, sizeof(mbuf));

    if (vehicle_state_odo_fresh(vs, now_ms))
    {
        int v = (int)vs->speed_cms;
        if (v > 9999) { v = 9999; }
        if (v < -999) { v = -999; }
        (void)snprintf(spd, sizeof(spd), "%4d", v);
    }
    else
    {
        (void)snprintf(spd, sizeof(spd), "  --");
    }

    if (vs->batt_valid) { (void)snprintf(pct, sizeof(pct), "%3u%%", (unsigned)(vs->batt_pct % 101U)); }
    else                { (void)snprintf(pct, sizeof(pct), " --%%"); }

    /* "MAN  25cm/s  87%" */
    if (vs->batt_enabled)
    {
        (void)snprintf(out, LINE16_SZ, "%-3.3s%.4scm/s %.4s", mode, spd, pct);
    }
    else if (s_page_ms == 0U)
    {
        /* Khong dung pin + dong 2 co dinh: dua trang thai 4 node len dong 1 ("MAN  25cm/s 1.34") */
        (void)snprintf(out, LINE16_SZ, "%-3.3s%.4scm/s %c%c%c%c", mode, spd,
                       hb_char(vs->hb[0], '1'), hb_char(vs->hb[1], '2'),
                       hb_char(vs->hb[2], '3'), self_char(vs));
    }
    else
    {
        (void)snprintf(out, LINE16_SZ, "%-3.3s%.4scm/s", mode, spd);   /* Khong dung pin */
    }
}

/* Dong 2 khi khong co canh bao: doi trang moi 2 s (pin + doc / heartbeat / ODO + Yaw) */
static void row16_page(const vehicle_state_t *vs, uint32_t now_ms, char *out)
{
    char num[16];
    char a[16];
    char b[16];
    uint32_t page = (now_ms / s_page_ms) % 3U;

    if (page == 0U)
    {
        if (vs->batt_valid)
        {
            fmt_x10_unsigned(num, sizeof(num), round_x10(vs->batt_v));
            (void)snprintf(a, sizeof(a), "B:%.4sV", num);
        }
        else
        {
            (void)snprintf(a, sizeof(a), "B:--.-V");
        }

        fmt_pitch(vs, b, sizeof(b));
        if (vs->batt_enabled)
        {
            (void)snprintf(out, LINE16_SZ, "%.7s %.7s", a, b);          /* "B:11.8V P:+12.5" */
        }
        else
        {
            (void)snprintf(out, LINE16_SZ, "Goc doc %.7s", b);          /* "Goc doc P:+12.5" */
        }
    }
    else if (page == 1U)
    {
        const char *self = vs->imu_calibrating ? "CA" : (vs->imu_ok ? "OK" : "ER");
        (void)snprintf(out, LINE16_SZ, "1%s 2%s 3%s 4%s",               /* "1OK 2OK 3OF 4ER" */
                       hb_code(vs->hb[0]), hb_code(vs->hb[1]), hb_code(vs->hb[2]), self);
    }
    else
    {
        if (vehicle_state_odo_fresh(vs, now_ms))
        {
            (void)snprintf(a, sizeof(a), "ODO:%5u", (unsigned)vs->odo_cm);
        }
        else
        {
            (void)snprintf(a, sizeof(a), "ODO:  ---");
        }

        fmt_yaw(vs, b, sizeof(b));
        (void)snprintf(out, LINE16_SZ, "%.9s %.6s", a, b);              /* "ODO:  150 Y:+090" */
    }
}

static void row16_info(const vehicle_state_t *vs, uint32_t now_ms, char *out)
{
    char num[16];

    if (vs->crash_latched)
    {
        fmt_x10_unsigned(num, sizeof(num), round_x10(vs->crash_peak_g));
        (void)snprintf(out, LINE16_SZ, "!! CRASH %.4sg", num);
    }
    else if (vs->aeb_active)
    {
        (void)snprintf(out, LINE16_SZ, "!! AEB    %3ucm", (unsigned)vs->aeb_distance_cm);
    }
    else if (vs->can_state == VS_CAN_BUS_OFF)
    {
        (void)snprintf(out, LINE16_SZ, "!! CAN BUS-OFF");
    }
    else if (vs->can_state == VS_CAN_WARNING)
    {
        (void)snprintf(out, LINE16_SZ, "CAN ERR: NO ACK?");
    }
    else if (vs->batt_low)
    {
        (void)snprintf(out, LINE16_SZ, "!! LOW BATTERY");
    }
    else if (s_page_ms == 0U)
    {
        /* Dong 2 co dinh: goc doc + goc Yaw ("P:+12.5 Y:+090") */
        char pb[16];
        char yb[16];
        fmt_pitch(vs, pb, sizeof(pb));
        fmt_yaw(vs, yb, sizeof(yb));
        (void)snprintf(out, LINE16_SZ, "%.7s %.6s", pb, yb);
    }
    else
    {
        row16_page(vs, now_ms, out);
    }
}

void cluster_display_render_1602(const vehicle_state_t *vs, uint32_t now_ms, cluster_lines_t out)
{
    row16_mode_speed_batt(vs, now_ms, out[0]);
    row16_info(vs, now_ms, out[1]);
    out[2][0] = '\0';
    out[3][0] = '\0';
}

void cluster_display_splash_1602(cluster_lines_t out)
{
    (void)snprintf(out[0], LINE16_SZ, "SMART CAR CAN");
    (void)snprintf(out[1], LINE16_SZ, "NODE4 CLUSTER");
    out[2][0] = '\0';
    out[3][0] = '\0';
}
