#ifndef SMARTCAR_MOTION_H
#define SMARTCAR_MOTION_H
#include "../Services/route.h"
// Speeds in cm/s, signed wheel travel in cm, yaw and tolerance in degrees.
typedef struct {
    float kp, ki, kd, ff, pitch_gain, max_speed, auto_speed, turn_speed;
    float track_cm, yaw_tol_deg, turn_wheel_tol_cm, stop_speed;
    uint32_t phase_timeout_ms;
} Calibration;
typedef struct {
    bool valid;
    float speed[2], travel[2], total_cm;
    float speed_f[2];       /* cm/s đo trên cửa sổ ~200 ms (cho PID cruise, ít nhảy bậc hơn) */
    uint32_t at;
} Wheels;
typedef struct {
    float integral[2], previous[2], start[2], yaw_goal;
    int pwm[2], step, phase;
    uint32_t phase_at, pid_at;
    bool pid_ready;
} Motion;
bool calibration_ok(const Calibration *c);
void motion_reset(Motion *m);
// -1 = failure, 0 = targets available, 1 = route complete.
int route_targets(Motion *m, const Calibration *c, const Route *r, const Wheels *w,
                  float yaw, uint32_t now, float target[2]);
void speed_pid(Motion *m, const Calibration *c, const Wheels *w, float pitch,
               const float target[2], int cap, uint32_t now);
#endif
