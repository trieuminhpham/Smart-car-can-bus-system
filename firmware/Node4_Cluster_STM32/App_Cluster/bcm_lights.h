/**
 * @file    bcm_lights.h
 * @brief   Body Control: xi-nhan, hazard, den phanh, coi. Thuan logic - chi tinh trang thai
 *          bat/tat, viec ghi GPIO do tang app lam.
 *
 * Thu tu uu tien coi:  CRASH (100/100 ms) > AEB (250/250 ms) > tieng "chip" ngan
 *                      (node offline: 2 tieng; pin yeu: 1 tieng / 20 s).
 */
#ifndef BCM_LIGHTS_H
#define BCM_LIGHTS_H

#include <stdint.h>
#include <stdbool.h>
#include "can_codec_ext.h"

#define BCM_TURN_NONE    0
#define BCM_TURN_LEFT   (-1)
#define BCM_TURN_RIGHT  (+1)

typedef struct {
    bool    crash;          /* Dang khoa trang thai va cham -> hazard + coi nhanh */
    bool    aeb;            /* Node 3 dang phanh khan cap -> den phanh + coi */
    bool    brake_request;  /* Lenh dung trong khi xe con chay -> den phanh */
    int8_t  turn;           /* BCM_TURN_LEFT / NONE / RIGHT */
    bool    low_battery;
    bool    node_offline_event; /* Co 1 node vua OFFLINE (canh len) */
} bcm_inputs_t;

typedef struct {
    bool turn_left;
    bool turn_right;
    bool brake;
    bool buzzer;
} bcm_outputs_t;

typedef struct {
    int8_t   blink_mode;        /* 0 = tat, -1 trai, +1 phai, 2 = hazard */
    uint32_t blink_start_ms;
    uint8_t  alarm;             /* 0 = khong, 1 = AEB, 2 = CRASH */
    uint32_t alarm_start_ms;
    uint8_t  chirp_count;
    uint16_t chirp_on_ms;
    uint32_t chirp_start_ms;
    bool     low_batt_prev;
    uint32_t low_batt_last_ms;
} bcm_t;

void bcm_init(bcm_t *b);
void bcm_update(bcm_t *b, const bcm_inputs_t *in, uint32_t now_ms, bcm_outputs_t *out);

/** Quyet dinh xi-nhan: Mode Manual theo Steer cua 0x100, mode tu dong theo toc do quay gyro */
int8_t bcm_turn_request(uint8_t mode, bool manual_fresh, int8_t steer, float yaw_rate_dps);

/** Den phanh khi nguoi lai ra lenh dung (Mode Manual) ma xe van con chay */
bool bcm_brake_request(uint8_t mode, bool manual_fresh, const can_msg_manual_t *manual, int16_t speed_cms);

#endif /* BCM_LIGHTS_H */
