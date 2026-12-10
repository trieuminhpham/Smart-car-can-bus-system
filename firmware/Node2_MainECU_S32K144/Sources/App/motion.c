#include "motion.h"
#include <math.h>
static float wrap(float v) {
    if (v>=180) v-=360;
    if (v< -180) v+=360;
    return v;
}
bool calibration_ok(const Calibration *c) {
    return isfinite(c->kp) && c->kp>0 && isfinite(c->ki) && c->ki>=0 &&
        isfinite(c->kd) && c->kd>=0 && isfinite(c->ff) && c->ff>=0 &&
        isfinite(c->pitch_gain) && c->max_speed>0 && c->max_speed<=255 &&
        c->auto_speed>0 && c->auto_speed<=c->max_speed && c->turn_speed>0 &&
        c->turn_speed<=c->max_speed && c->track_cm>0 && isfinite(c->track_cm) &&
        c->yaw_tol_deg>0 && c->yaw_tol_deg<45 && c->turn_wheel_tol_cm>0 &&
        c->turn_wheel_tol_cm<c->track_cm*0.78539816f && c->phase_timeout_ms>20 &&
        c->stop_speed>=0 && c->stop_speed<c->turn_speed;
}
void motion_reset(Motion *m) { *m=(Motion){0}; }
static void new_phase(Motion *m, int phase, const Wheels *w, uint32_t now) {
    m->phase=phase; m->phase_at=now;
    memcpy(m->start,w->travel,sizeof m->start);
    m->pid_ready=false;
    memset(m->integral,0,sizeof m->integral);
    memset(m->pwm,0,sizeof m->pwm);
}
// 1 turn, 2 settle after turn, 3 forward, 4 settle after cell.
int route_targets(Motion *m, const Calibration *c, const Route *r, const Wheels *w,
                  float yaw, uint32_t now, float target[2]) {
    target[0]=target[1]=0;
    if (!r->ready || m->step>=r->total) return -1;
    int turn=r->steps[m->step]==1 ? 1 : -1;
    if (!m->phase) {
        new_phase(m,r->steps[m->step] ? 1 : 3,w,now);
        m->yaw_goal=wrap(yaw+90*turn);
    }
    if (now-m->phase_at>c->phase_timeout_ms) return -1;
    float dl=w->travel[0]-m->start[0], dr=w->travel[1]-m->start[1];
    if (m->phase==1) {
        float err=wrap(m->yaw_goal-yaw)*turn;
        if (err < -c->yaw_tol_deg) return -1;
        if (err>c->yaw_tol_deg) {
            target[0]=-turn*c->turn_speed; target[1]=turn*c->turn_speed;
        } else {
            float arc=c->track_cm*0.78539816f;
            if (fabsf(dl+turn*arc)>c->turn_wheel_tol_cm ||
                fabsf(dr-turn*arc)>c->turn_wheel_tol_cm) return -1;
            new_phase(m,2,w,now);
        }
    } else if (m->phase==3) {
        if ((dl+dr)*0.5f<10) target[0]=target[1]=c->auto_speed;
        else new_phase(m,4,w,now);
    } else if (now-m->phase_at>=20 && now-w->at<now-m->phase_at &&
               fabsf(w->speed[0])<=c->stop_speed && fabsf(w->speed[1])<=c->stop_speed) {
        if (m->phase==2) new_phase(m,3,w,now);
        else { m->phase=0; if (++m->step==r->total) return 1; }
    }
    return 0;
}
void speed_pid(Motion *m, const Calibration *c, const Wheels *w, float pitch,
               const float target[2], int cap, uint32_t now) {
    if (!target[0] && !target[1]) {
        memset(m->pwm,0,sizeof m->pwm); memset(m->integral,0,sizeof m->integral);
        m->pid_ready=false; return;
    }
    uint32_t elapsed=now-m->pid_at;
    if (m->pid_ready && elapsed<20) return;
    float dt=m->pid_ready ? elapsed*0.001f : 0.020f;
    for (int i=0;i<2;i++) {
        float sign=target[i]<0 ? -1.0f : 1.0f;
        float err=(target[i]-w->speed_f[i])*sign;   /* tốc độ lọc 200 ms */
        float deriv=m->pid_ready ? (err-m->previous[i])/dt : 0;
        float raw=c->ff*fabsf(target[i])+sign*c->pitch_gain*sinf(pitch*0.017453293f)
                  +c->kp*err+c->kd*deriv+m->integral[i];
        if ((raw<cap || err<0) && (raw>0 || err>0)) {
            m->integral[i]=fmaxf(-cap,fminf(cap,m->integral[i]+c->ki*err*dt));
        }
        m->pwm[i]=target[i]==0 ? 0 : (int)(sign*fminf(cap,fmaxf(0,raw)));
        m->previous[i]=err;
    }
    m->pid_ready=true; m->pid_at=now;
}
