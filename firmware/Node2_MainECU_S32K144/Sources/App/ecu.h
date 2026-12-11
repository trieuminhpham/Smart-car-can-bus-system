#ifndef SMARTCAR_ECU_H
#define SMARTCAR_ECU_H
#include "motion.h"
#include "distance.h"
enum {ST_INIT,ST_IDLE,ST_RUN,ST_AEB,ST_FAIL,ST_CRASH};
enum {WHY_RUN,WHY_CRASH,WHY_HW,WHY_STOP,WHY_HB,WHY_TOF,WHY_AEB,WHY_MANUAL,
      WHY_SENSOR,WHY_ZERO,WHY_REVERSE,WHY_CMD};
typedef struct {
    uint8_t mode, route_id, token, state, reason, previous_fault;
    bool armed, token_seen, permit, crash, aeb, aeb_latch, done, hardware_fault;
    SampleTime hb[3], dist_at, aeb_at, manual_at, pitch_at, yaw_at, neutral_at;
    uint8_t hb_code[3], dist[3], front_cm, speed, dir, cruise;
    bool cruise_on, manual_neutral;
    int8_t steer;
    Near near[3];
    int pitch, yaw, left, right, last_dir;
    unsigned invalid_count;
    uint32_t bad_mb;
    Route routes[2];
    Calibration cal;
    Wheels wheels;
    Motion motion;
    DistanceMove move;      /* đi theo quãng đường (0x150/0x151) */
    uint32_t moving_at;     /* lần cuối encoder thấy bánh quay hoặc encoder không hợp lệ */
    float cruise_start[2];  /* quãng đường 2 bánh lúc ARM (giữ thẳng khi cruise) */
} Ecu;
void ecu_init(Ecu *e);
void ecu_rx(Ecu *e, const Frame *f, uint8_t mb, uint32_t at, uint32_t now, Frame *ack);
void ecu_tick(Ecu *e, uint32_t now);
void ecu_link_reset(Ecu *e);
Frame ecu_status(const Ecu *e);
Frame ecu_odom(const Ecu *e);
bool ecu_encoder_ok(const Ecu *e,uint32_t now);
#endif
