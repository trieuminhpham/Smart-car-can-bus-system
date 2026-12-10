#include "ecu.h"
#include <math.h>
#include <stdlib.h>
#define PWM_LIMIT 100
#define CRUISE_SYNC_GAIN 2.0f   /* cruise: cm/s tốc độ đặt bớt đi cho mỗi cm bánh đi trước */
#define REVERSE_DWELL_MS 250U /* web Node 1 cho 300 ms o neutral truoc khi lui */
static bool ready(const Ecu *e) {return e->route_id && e->routes[e->route_id-1].ready;}
static void disarm(Ecu *e) {
    if (e->armed && e->mode==2 && e->route_id) e->routes[e->route_id-1]=(Route){0};
    if (distance_active(&e->move)) distance_end(&e->move,DM_ABORTED,DMC_STOPPED);
    e->armed=false; e->speed=0; e->dir=0; e->manual_neutral=false;
    e->left=e->right=0; motion_reset(&e->motion);
}
void ecu_init(Ecu *e) {
    *e=(Ecu){0};
    for (int i=0;i<3;i++) e->near[i].near=true;
    e->state=ST_INIT; e->reason=WHY_STOP;
}
void ecu_link_reset(Ecu *e) {
    disarm(e); e->permit=false;
    memset(e->hb,0,sizeof e->hb);
    e->dist_at.seen=e->aeb_at.seen=e->manual_at.seen=false;
    e->pitch_at.seen=e->yaw_at.seen=false; e->cruise_on=false;
    memset(e->routes,0,sizeof e->routes);
    for (int i=0;i<3;i++) e->near[i]=(Near){true,0};
}
bool ecu_encoder_ok(const Ecu *e,uint32_t now) {
    return e->wheels.valid && now-e->wheels.at<=60 && isfinite(e->wheels.speed[0]) &&
           isfinite(e->wheels.speed[1]) && isfinite(e->wheels.travel[0]) &&
           isfinite(e->wheels.travel[1]) && isfinite(e->wheels.total_cm);
}
static int interlock(Ecu *e,uint32_t now) {
    if (e->crash) return WHY_CRASH;
    if (e->hardware_fault) return WHY_HW;
    for (int i=0;i<3;i++) if (!fresh(e->hb[i],now,500) || e->hb_code[i]) return WHY_HB;
    if (!fresh(e->dist_at,now,300) || !fresh(e->aeb_at,now,300) || e->front_cm==255 ||
        e->dist[0]==255 || e->dist[1]==255 || e->dist[2]==255) return WHY_TOF;
    if (e->aeb || e->dist[0]<15) e->aeb_latch=true;
    if (e->aeb_latch && !e->aeb && !e->near[0].near && !e->near[1].near && !e->near[2].near)
        e->aeb_latch=false;
    if (e->aeb_latch) return WHY_AEB;
    if (e->bad_mb) return WHY_CMD;
    if (!e->mode && !fresh(e->manual_at,now,500)) return WHY_MANUAL;
    if (!e->mode && distance_active(&e->move) && !ecu_encoder_ok(e,now)) return WHY_SENSOR;
    if (e->mode && (!calibration_ok(&e->cal) || !ecu_encoder_ok(e,now) ||
        !fresh(e->pitch_at,now,150) || e->pitch==-32768)) return WHY_SENSOR;
    if (e->mode==2 && (!fresh(e->yaw_at,now,150) || e->yaw==-32768)) return WHY_SENSOR;
    if (e->mode==2 && !ready(e) && !e->done) return WHY_CMD;
    return 0;
}
static void fault(Ecu *e,int why) {
    if (distance_active(&e->move))       /* báo đúng lý do cho web trước khi disarm */
        distance_end(&e->move,DM_ABORTED,why==WHY_SENSOR ? DMC_NO_ENCODER : DMC_STOPPED);
    if (e->armed || why!=e->previous_fault) {
        e->permit=false;
        if(e->mode==1) e->cruise_on=false;
    }
    disarm(e); e->previous_fault=why; e->reason=why;
    e->state=why==WHY_CRASH ? ST_CRASH : (why==WHY_AEB ? ST_AEB : ST_FAIL);
}
static int capped(int x) {return x<0 ? 0 : (x>PWM_LIMIT ? PWM_LIMIT : x);}
void ecu_tick(Ecu *e,uint32_t now) {
    if (!ecu_encoder_ok(e,now) || e->wheels.speed[0]!=0 || e->wheels.speed[1]!=0) e->moving_at=now;
    for (int i=0;i<2;i++) route_expire(&e->routes[i],now);
    int why=interlock(e,now);
    if (why) {fault(e,why);return;}
    e->previous_fault=0;
    e->left=e->right=0;
    if (!e->armed) {e->state=ST_IDLE;e->reason=e->done?WHY_ZERO:WHY_STOP;return;}
    float target[2]={0,0};
    bool straight=false;
    if (!e->mode && distance_active(&e->move) && e->dir && e->speed)
        distance_end(&e->move,DM_ABORTED,DMC_MANUAL);   /* người lái chạm cần lái: giao lại Manual */
    if (!e->mode && distance_active(&e->move)) {
        int pwm[2];
        if (distance_step(&e->move,&e->wheels,now,pwm)==1) e->last_dir=0; /* đã đứng yên hẳn */
        target[0]=pwm[0]; target[1]=pwm[1]; straight=!distance_pivot(&e->move);
    } else if (!e->mode) {
        if (e->dir && e->speed) {
            /* Doi chieu chi hop le sau khi da giu lenh dung (neutral) du lau;
             * doi chieu truc tiep khong qua dung van bi khoa va phai ARM lai. */
            if (e->last_dir && e->last_dir!=e->dir &&
                e->neutral_at.seen && now-e->neutral_at.at>=REVERSE_DWELL_MS) e->last_dir=0;
            if (e->last_dir && e->last_dir!=e->dir) {
                e->state=ST_IDLE;e->reason=WHY_REVERSE;
                e->permit=false; disarm(e); return;
            }
            e->neutral_at.seen=false;
            int delta=e->speed*e->steer/100;
            int sign=e->dir==1 ? 1 : -1;
            target[0]=sign*capped(e->speed+delta);
            target[1]=sign*capped(e->speed-delta);
            e->last_dir=e->dir;
        } else if (!e->neutral_at.seen) stamp(&e->neutral_at,now);
    } else if (e->mode==1) {
        if (!e->cruise_on || !e->cruise) {disarm(e);e->state=ST_IDLE;e->reason=WHY_ZERO;return;}
        /* Giữ tốc độ bằng PID encoder (+ bù dốc pitch IMU trong speed_pid); giữ thẳng bằng
         * chênh quãng đường 2 bánh từ lúc ARM: bánh đi trước được đặt chậm lại. */
        float v=fminf(e->cruise,e->cal.max_speed);
        float split=(e->wheels.travel[0]-e->cruise_start[0])-(e->wheels.travel[1]-e->cruise_start[1]);
        float corr=fmaxf(-0.5f*v,fminf(0.5f*v,CRUISE_SYNC_GAIN*split));
        target[0]=v-corr; target[1]=v+corr; straight=true;
    } else {
        int result=route_targets(&e->motion,&e->cal,&e->routes[e->route_id-1],
                                 &e->wheels,e->yaw*0.1f,now,target);
        if (result<0) {fault(e,WHY_CMD);return;}
        if (result>0) {e->done=true;disarm(e);e->state=ST_IDLE;e->reason=WHY_ZERO;return;}
    }
    bool pivot=target[0]*target[1]<0;
    /* Đi theo quãng đường là đi thẳng: chênh PWM nhỏ để giữ thẳng không phải là rẽ. */
    if (((pivot || (!straight && target[1]>target[0])) && e->near[1].near) ||
        ((pivot || (!straight && target[0]>target[1])) && e->near[2].near)) {
        e->aeb_latch=true;fault(e,WHY_AEB);return;
    }
    if (e->mode) {
        speed_pid(&e->motion,&e->cal,&e->wheels,e->pitch*0.1f,target,PWM_LIMIT,now);
        e->left=e->motion.pwm[0]; e->right=e->motion.pwm[1];
    } else { e->left=(int)target[0];e->right=(int)target[1]; }
    e->state=(e->left || e->right)?ST_RUN:ST_IDLE;
    e->reason=e->state==ST_RUN?WHY_RUN:WHY_ZERO;
}
void ecu_rx(Ecu *e,const Frame *f,uint8_t mb,uint32_t at,uint32_t now,Frame *ack) {
    const uint8_t *d=f->data;
    *ack=(Frame){0};
    if (f->id==0x140) {
        *ack=route_accept(e->routes,f,e->armed,at);
        if (!valid_wire(f)) ++e->invalid_count;
        return;
    }
    if (!valid_wire(f)) {
        ++e->invalid_count;
        e->bad_mb|=1UL<<mb; e->permit=false; disarm(e);
        return;
    }
    e->bad_mb &= ~(1UL<<mb);
    switch (f->id) {
    case 0x020: e->crash |= d[0]==0xaa; break;
    case 0x030:
        if (!d[0]) {
            bool next=!e->token_seen || d[1]!=e->token;
            disarm(e);
            if (next) {
                distance_forget(&e->move);
                e->token_seen=true; e->permit=true; e->token=d[1]; e->done=false;
                e->cruise_on=false;
                for (int i=0;i<2;i++) if(e->routes[i].staging) e->routes[i]=(Route){0};
            }
        } else if (e->permit && e->token==d[1]) {
            e->permit=false; // one attempt, including an unsuccessful ARM
            if (now-at<=100 && !interlock(e,now) && (e->mode!=0 || e->manual_neutral) &&
                (e->mode!=1 || (e->cruise && e->cruise_on)) && (e->mode!=2 || ready(e))) {
                e->armed=true; e->last_dir=0; e->neutral_at.seen=false; // explicit stationary confirmation for new session
                memcpy(e->cruise_start,e->wheels.travel,sizeof e->cruise_start);
                motion_reset(&e->motion);
            }
        }
        break;
    case 0x050:
        e->aeb=d[0]; e->front_cm=d[1]; stamp(&e->aeb_at,at);
        if (e->aeb && e->front_cm!=255) e->aeb_latch=true;
        break;
    case 0x100:
        if (!e->mode) {
            stamp(&e->manual_at,at);
            e->manual_neutral=!d[0] || !d[2];
            if (e->armed) {e->speed=d[0];e->steer=can_get_i8(d[1]);e->dir=d[2];}
        }
        break;
    case 0x120:
        if (!e->armed && (e->mode!=d[0] || (d[0]==2 && e->route_id!=d[1]))) {
            e->mode=d[0]; e->route_id=e->mode==2?d[1]:0;
            e->cruise_on=false;e->manual_neutral=false;e->manual_at.seen=false;
            motion_reset(&e->motion);
        }
        break;
    case 0x130:
        if (e->mode==1) {
            e->cruise=d[0]; e->cruise_on=d[1] && d[0];
            if (!e->cruise_on && e->armed) disarm(e);
        }
        break;
    case 0x150:
        if (!distance_take(&e->move,f)) break;            /* Gateway gửi lặp cùng lệnh */
        if (!can_get_u16_le(d+1)) distance_end(&e->move,DM_ABORTED,DMC_CANCEL);
        else if (distance_active(&e->move)) distance_end(&e->move,DM_ABORTED,DMC_BUSY);
        else if (e->mode) distance_end(&e->move,DM_ABORTED,DMC_MODE);
        else if (!e->armed) distance_end(&e->move,DM_ABORTED,DMC_NOT_ARMED);
        else if (!ecu_encoder_ok(e,now)) distance_end(&e->move,DM_ABORTED,DMC_NO_ENCODER);
        else if (e->dir && e->speed) distance_end(&e->move,DM_ABORTED,DMC_MANUAL);
        else if (now-e->moving_at<DIST_STILL_MS) distance_end(&e->move,DM_ABORTED,DMC_NOT_STILL);
        else {
            distance_begin(&e->move,&e->wheels,now);
            e->last_dir=d[3];
            e->neutral_at.seen=false;   /* sau lệnh phải đứng yên lại đủ 250 ms mới cho đổi chiều tay */
        }
        break;
    case 0x250:
        memcpy(e->dist,d,3);stamp(&e->dist_at,at);
        for (int i=0;i<3;i++) update_near(&e->near[i],d[i]);
        if(d[0]<15) e->aeb_latch=true;
        break;
    case 0x300: e->pitch=can_get_i16_le(d); stamp(&e->pitch_at,at); break;
    case 0x310: e->yaw=can_get_i16_le(d); stamp(&e->yaw_at,at); break;
    case 0x700: case 0x702: case 0x703: {
        int i=f->id==0x700 ? 0 : f->id-0x701; e->hb_code[i]=d[0]; stamp(&e->hb[i],at); break;
    }
    default: break;
    }
}
Frame ecu_status(const Ecu *e) {
    Frame f={0x210,5,{e->mode,e->state,e->reason,0,e->token}};
    f.data[3]=e->armed | (e->wheels.valid?2:0) | (ready(e)?4:0) | (e->done?8:0);
    return f;
}
Frame ecu_odom(const Ecu *e) {
    Frame f={0x200,4,{0}};
    if (e->wheels.valid) {
        /* tốc độ lọc 200 ms: cửa sổ 20 ms chỉ phân giải ~25 cm/s nên số hiển thị nhảy bậc */
        float speed=lroundf((e->wheels.speed_f[0]+e->wheels.speed_f[1])*0.5f);
        uint16_t v=(uint16_t)(int16_t)fmaxf(-32768,fminf(32767,speed));
        uint16_t cm=(uint16_t)fmodf(e->wheels.total_cm,65536.0f);
        f.data[0]=v&255; f.data[1]=v>>8; f.data[2]=cm&255; f.data[3]=cm>>8;
    }
    return f;
}
