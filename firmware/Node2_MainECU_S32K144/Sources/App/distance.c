#include "distance.h"
#include <math.h>
static float clamp(float x,float lo,float hi) {return x<lo ? lo : (x>hi ? hi : x);}
bool distance_active(const DistanceMove *m) {
    return m->state==DM_RUN || m->state==DM_STOPPING;
}
bool distance_pivot(const DistanceMove *m) {return m->sign[0]!=m->sign[1];}
bool distance_take(DistanceMove *m, const Frame *f) {
    if (m->has_last && !memcmp(m->last,f->data,8)) return false;
    memcpy(m->last,f->data,8); m->has_last=true;
    m->seq=f->data[0];
    return true;
}
void distance_begin(DistanceMove *m, const Wheels *w, uint32_t now) {
    const uint8_t *d=m->last;
    m->target_mm=can_get_u16_le(d+1);
    /* 1 tiến, 2 lùi, 3 quay trái (trái lùi, phải tiến), 4 quay phải (trái tiến, phải lùi) */
    m->sign[0]=(d[3]==1 || d[3]==4) ? 1 : -1;
    m->sign[1]=(d[3]==1 || d[3]==3) ? 1 : -1;
    m->pwm_max=d[4]; m->pwm_min=d[5]; m->lead_mm=d[6];
    memcpy(m->start,w->travel,sizeof m->start);
    m->travel_cm=0;
    m->at=m->quiet_at=now;
    m->timeout_ms=2000U+(uint32_t)m->target_mm*1000U/DIST_MIN_SPEED_MM_S;
    m->state=DM_RUN; m->code=DMC_OK;
}
void distance_end(DistanceMove *m, uint8_t state, uint8_t code) {
    if (!distance_active(m)) {                  /* từ chối lệnh mới: hiển thị đích của lệnh đó */
        m->target_mm=can_get_u16_le(m->last+1);
        m->travel_cm=0;
    }
    m->state=state; m->code=code;
}
void distance_forget(DistanceMove *m) {m->has_last=false;}
int distance_step(DistanceMove *m, const Wheels *w, uint32_t now, int pwm[2]) {
    pwm[0]=pwm[1]=0;
    if (!distance_active(m)) return 0;
    float sl=(w->travel[0]-m->start[0])*m->sign[0], sr=(w->travel[1]-m->start[1])*m->sign[1];
    m->travel_cm=(sl+sr)*0.5f;
    if (m->state==DM_RUN) {
        float lead=m->lead_mm*0.1f, remain=m->target_mm*0.1f-m->travel_cm;
        if (remain<=lead) {m->state=DM_STOPPING; m->stop_at=m->quiet_at=now; return 0;}
        if (now-m->at>m->timeout_ms) {distance_end(m,DM_ABORTED,DMC_TIMEOUT); return 0;}
        float lo=m->pwm_min, span=(float)m->pwm_max-lo;
        float base=lo+span*clamp((remain-lead)/DIST_SLOW_ZONE_CM,0,1);
        float ramp=lo+span*clamp((float)(now-m->at)/DIST_RAMP_MS,0,1);
        if (ramp<base) base=ramp;
        float corr=DIST_SYNC_GAIN*(sl-sr);
        float l=clamp(base-corr,0,m->pwm_max), r=clamp(base+corr,0,m->pwm_max);
        pwm[0]=m->sign[0]*(int)lroundf(l); pwm[1]=m->sign[1]*(int)lroundf(r);
        return 0;
    }
    /* DM_STOPPING: PWM = 0, chờ 2 bánh hết xung */
    if (!w->valid || w->speed[0]!=0 || w->speed[1]!=0) m->quiet_at=now;
    if (now-m->quiet_at>=DIST_SETTLE_MS) {m->state=DM_DONE; m->code=DMC_OK; return 1;}
    if (now-m->stop_at>=DIST_STOP_MAX_MS) {m->state=DM_DONE; m->code=DMC_OK;}
    return 0;
}
Frame distance_status(const DistanceMove *m) {
    long mm=lroundf(m->travel_cm*10.0f);
    if (mm<-32768) mm=-32768;
    if (mm>32767) mm=32767;
    uint16_t t=(uint16_t)(int16_t)mm;
    Frame f={0x151,7,{m->seq,m->state,m->code,(uint8_t)(t&255),(uint8_t)(t>>8),
                      (uint8_t)(m->target_mm&255),(uint8_t)(m->target_mm>>8)}};
    return f;
}
