/**
 * @file    bcm_lights.c
 */
#include "bcm_lights.h"
#include "node4_config.h"
#include <string.h>

#define BLINK_HAZARD        2
#define ALARM_NONE          0U
#define ALARM_AEB           1U
#define ALARM_CRASH         2U

#define CRASH_ON_MS         100U
#define CRASH_PERIOD_MS     200U
#define AEB_ON_MS           250U
#define AEB_PERIOD_MS       500U
#define CHIRP_PERIOD_MS     160U

void bcm_init(bcm_t *b)
{
    memset(b, 0, sizeof(*b));
}

static bool pattern_on(uint32_t elapsed, uint32_t on_ms, uint32_t period_ms)
{
    return (elapsed % period_ms) < on_ms;
}

static void chirp_start(bcm_t *b, uint8_t count, uint16_t on_ms, uint32_t now_ms)
{
    b->chirp_count    = count;
    b->chirp_on_ms    = on_ms;
    b->chirp_start_ms = now_ms;
}

void bcm_update(bcm_t *b, const bcm_inputs_t *in, uint32_t now_ms, bcm_outputs_t *out)
{
    /* ---------- Xi-nhan / Hazard ---------- */
    int8_t mode = in->crash ? (int8_t)BLINK_HAZARD : in->turn;
    if (mode != b->blink_mode)
    {
        b->blink_mode     = mode;
        b->blink_start_ms = now_ms;     /* Bat dau chu ky bang pha SANG */
    }

    bool blink_phase = pattern_on(now_ms - b->blink_start_ms,
                                  CFG_BLINK_HALF_PERIOD_MS, 2U * CFG_BLINK_HALF_PERIOD_MS);

    out->turn_left  = blink_phase && ((mode == BCM_TURN_LEFT)  || (mode == BLINK_HAZARD));
    out->turn_right = blink_phase && ((mode == BCM_TURN_RIGHT) || (mode == BLINK_HAZARD));

    /* ---------- Den phanh ---------- */
    out->brake = in->crash || in->aeb || in->brake_request;

    /* ---------- Coi ---------- */
    uint8_t alarm = in->crash ? ALARM_CRASH : (in->aeb ? ALARM_AEB : ALARM_NONE);
    if (alarm != b->alarm)
    {
        b->alarm          = alarm;
        b->alarm_start_ms = now_ms;
    }

    if (in->node_offline_event)
    {
        chirp_start(b, 2U, 80U, now_ms);
    }

    if (in->low_battery)
    {
        bool first = !b->low_batt_prev;
        if (first || ((uint32_t)(now_ms - b->low_batt_last_ms) >= CFG_LOW_BATT_BEEP_PERIOD_MS))
        {
            b->low_batt_last_ms = now_ms;
            if (b->chirp_count == 0U)
            {
                chirp_start(b, 1U, 150U, now_ms);
            }
        }
    }
    b->low_batt_prev = in->low_battery;

    bool buzzer = false;
    if (alarm == ALARM_CRASH)
    {
        buzzer = pattern_on(now_ms - b->alarm_start_ms, CRASH_ON_MS, CRASH_PERIOD_MS);
    }
    else if (alarm == ALARM_AEB)
    {
        buzzer = pattern_on(now_ms - b->alarm_start_ms, AEB_ON_MS, AEB_PERIOD_MS);
    }
    else if (b->chirp_count > 0U)
    {
        uint32_t elapsed = now_ms - b->chirp_start_ms;
        uint32_t total   = (uint32_t)b->chirp_count * CHIRP_PERIOD_MS;
        if (elapsed >= total)
        {
            b->chirp_count = 0U;
        }
        else
        {
            buzzer = pattern_on(elapsed, b->chirp_on_ms, CHIRP_PERIOD_MS);
        }
    }
    out->buzzer = buzzer;
}

int8_t bcm_turn_request(uint8_t mode, bool manual_fresh, int8_t steer, float yaw_rate_dps)
{
    if (mode == (uint8_t)DRIVE_MODE_MANUAL)
    {
        if (!manual_fresh) { return BCM_TURN_NONE; }
        if (steer <= -CFG_TURN_STEER_THRESHOLD) { return BCM_TURN_LEFT; }
        if (steer >=  CFG_TURN_STEER_THRESHOLD) { return BCM_TURN_RIGHT; }
        return BCM_TURN_NONE;
    }

    /* Cruise / Map ao: Yaw rate > 0 la quay trai */
    if (yaw_rate_dps >=  CFG_TURN_YAWRATE_DPS) { return BCM_TURN_LEFT; }
    if (yaw_rate_dps <= -CFG_TURN_YAWRATE_DPS) { return BCM_TURN_RIGHT; }
    return BCM_TURN_NONE;
}

bool bcm_brake_request(uint8_t mode, bool manual_fresh, const can_msg_manual_t *manual, int16_t speed_cms)
{
    if ((mode != (uint8_t)DRIVE_MODE_MANUAL) || !manual_fresh || (manual == NULL))
    {
        return false;
    }
    bool stop_cmd = (manual->direction == (uint8_t)DRIVE_DIR_STOP) || (manual->speed_pct == 0U);
    int16_t spd   = (speed_cms < 0) ? (int16_t)(-speed_cms) : speed_cms;
    return stop_cmd && (spd > CFG_BRAKE_SPEED_MIN_CMS);
}
