/* Host simulation: chạy main.c + ecu.c + distance.c + wheel_input.c + vehicle_encoder.c THẬT
 * với thanh ghi giả, bus CAN giả và mô hình xe (motor vùng chết, quán tính, encoder LM393 1 kênh). */
#define _DEFAULT_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <sys/wait.h>
#include "Sources/App/ecu.h"
#include "Sources/Services/can_port.h"
#include "Sources/HAL/ecu_board.h"
#include "Sources/HAL/hal_timebase.h"
#include "S32K144.h"
#include "Sources/Common/encoder_profile.h"   /* lấy chân và cm/xung thật */
#include "interrupt_manager.h"

PORT_Type fake_ports[5]; GPIO_Type fake_gpio[5]; PCC_Type fake_pcc; LPIT_Type fake_lpit;
static isr_t handlers[5];
void INT_SYS_InstallHandler(IRQn_Type irq, isr_t h, isr_t *old) {(void)old; handlers[irq-PORTA_IRQn]=h;}
void INT_SYS_EnableIRQ(IRQn_Type irq) {(void)irq;}
void INT_SYS_DisableIRQGlobal(void) {}
void INT_SYS_EnableIRQGlobal(void) {}

/* ---------- time ---------- */
static uint64_t now_us;
#ifndef ENCODER_LPIT_CH          /* bản encoder không dùng LPIT */
#define ENCODER_LPIT_CH 3
#endif
static void lpit_at(uint64_t us) {   /* LPIT0 8 MHz đếm xuống */
    if (fake_lpit.TMR[ENCODER_LPIT_CH].TCTRL&1u) fake_lpit.TMR[ENCODER_LPIT_CH].CVAL=0xFFFFFFFFu-(uint32_t)(us*8u);
}
uint32_t hal_timebase_now_ms(void) {now_us+=10; lpit_at(now_us); return (uint32_t)(now_us/1000);}
void hal_timebase_init(void) {}
void hal_timebase_delay_ms(uint32_t ms) {now_us+=ms*1000ULL;}
static uint32_t T(void) {return (uint32_t)(now_us/1000);}

/* ---------- motor driver ---------- */
static int applied[2]; static bool motor_fault;
bool board_init(void) {return true;}
bool board_watchdog_start(void) {return true;}
bool board_motor(int l,int r) {
    int t[2]={l,r};
    for (int i=0;i<2;i++) if (abs(t[i])>100 || applied[i]*t[i]<0) motor_fault=true;
    if (motor_fault) {applied[0]=applied[1]=0; return false;}
    applied[0]=l; applied[1]=r; return true;
}

/* ---------- CAN ---------- */
static CanEvent rxq[512]; static unsigned qh,qt;
static const uint16_t mbmap[19]={0x020,0x050,0x100,0x120,0x130,0x140,0x030,0x250,0x701,
    0x300,0x310,0x150,0x700,0x702,0x703,0x200,0x141,0x210,0x151};
static void inject(uint16_t id,uint8_t len,const uint8_t *d) {
    CanEvent e={{id,len,{0}},0,T()}; memcpy(e.frame.data,d,len);
    for (int i=0;i<19;i++) if (mbmap[i]==id) e.mb=(uint8_t)i;
    rxq[qh++%512]=e;
}
bool can_port_start(void) {return true;}
void can_port_close(void) {}
bool can_port_fault(void) {return false;}
bool can_port_overflow(void) {return false;}
bool can_port_take(CanEvent *e) {if (qh==qt) return false; *e=rxq[qt++%512]; return true;}
static Frame st210, st151; static int n151; static uint8_t prev151_state=255; static bool seen_sensor_fail;
static bool verbose;
int can_port_send(const Frame *f) {
    if (f->id==0x210) {st210=*f; if (f->data[1]==ST_FAIL && f->data[2]==WHY_SENSOR) seen_sensor_fail=true;}
    if (f->id==0x151) {
        st151=*f; ++n151;
        if (!valid_wire(f)) {printf("  !! invalid 0x151 sent\n"); exit(3);}
        if (verbose && f->data[1]!=prev151_state) {
            int16_t mm=can_get_i16_le(f->data+3);
            printf("  t=%5u 0x151 seq=%u st=%u code=%u mm=%d target=%u\n",T(),f->data[0],f->data[1],
                   f->data[2],mm,can_get_u16_le(f->data+5));
            prev151_state=f->data[1];
        }
    }
    return 1;
}

/* ---------- car physics ---------- */
static double x[2], v[2];               /* cm, cm/s */
static double gain[2]={0.45,0.40};      /* bánh phải yếu hơn ~10% */
static const double dead=22.0;          /* % PWM chưa quay */
static bool sensor_dead[2];
/* Mô hình nhiễu: chatter = số lần dội thêm sau mỗi sườn thật (cách nhau 0,3 ms, số chẵn);
 * glitch_hz[i] = xung gai (xuống rồi lên sau 5 ms) lặp đều, kể cả khi bánh đứng yên. */
static int chatter; static double glitch_hz[2]; static uint64_t next_glitch_us[2], glitch_back_us[2];
static void fire(int i, uint64_t t_us) {
    const EncoderProfile *ep=&profile[i]; uint32_t bit=1u<<ep->a_pin;
    lpit_at(t_us);
    fake_ports[ep->a_port].ISFR=bit;
    if (handlers[ep->a_port]) handlers[ep->a_port]();
    fake_ports[ep->a_port].ISFR=0;
}
static void set_level(int i, int lv) {
    const EncoderProfile *ep=&profile[i]; uint32_t bit=1u<<ep->a_pin;
    fake_gpio[ep->a_port].PDIR = lv ? (fake_gpio[ep->a_port].PDIR|bit) : (fake_gpio[ep->a_port].PDIR&~bit);
}
static int get_level(int i) {const EncoderProfile *ep=&profile[i]; return (fake_gpio[ep->a_port].PDIR>>ep->a_pin)&1u;}
static long edge_idx[2];
static void physics(double dt, uint64_t t_us) {
    for (int i=0;i<2;i++) {
        if (sensor_dead[i]) {/* không có xung */}
        else if (glitch_back_us[i] && t_us>=glitch_back_us[i]) {glitch_back_us[i]=0; set_level(i,!get_level(i)); fire(i,t_us);}
        else if (glitch_hz[i]>0 && t_us>=next_glitch_us[i]) {
            next_glitch_us[i]=t_us+(uint64_t)(1e6/glitch_hz[i]);
            glitch_back_us[i]=t_us+5000; set_level(i,!get_level(i)); fire(i,t_us);
        }
        double p=applied[i], vss=p>0?fmax(0,p-dead)*gain[i]:(p<0?-fmax(0,-p-dead)*gain[i]:0);
        double tau=p?0.08:0.05;
        v[i]+=(vss-v[i])*dt/tau;
        if (!p && fabs(v[i])<0.3) v[i]=0;
        x[i]+=v[i]*dt;
        const EncoderProfile *ep=&profile[i];
        long e=(long)floor(x[i]/ep->cm_per_edge);
        while (e!=edge_idx[i]) {
            edge_idx[i]+= e>edge_idx[i] ? 1 : -1;
            if (sensor_dead[i]) continue;
            /* mức chân DO đổi mỗi sườn (ISFR thật là write-1-to-clear) */
            int lv=(int)(edge_idx[i]&1);
            set_level(i,lv); fire(i,t_us);
            for (int c=0;c<chatter;c++) {set_level(i,(c&1)?lv:!lv); fire(i,t_us+300*(c+1));}
        }
    }
}

/* ---------- bus traffic of other nodes + scenario ---------- */
static uint8_t tof[3]={100,100,100}, aeb=0, man[3]={0,0,0};
static int16_t pitch_x10=0;                     /* 0x300 từ Node 4 (IMU), -32768 = lỗi */
typedef void (*scenario_t)(uint32_t t);
static scenario_t scen;
static uint32_t last_ms, last_phys_us;
static void finish(bool pass,const char *msg) {
    printf("  %s: %s  (real L=%.2f R=%.2f avg=%.2f cm, t=%u ms)\n",pass?"PASS":"FAIL",msg,x[0],x[1],(x[0]+x[1])/2,T());
    fflush(stdout); _exit(pass?0:1);
}
void board_watchdog_kick(void) {
    uint64_t us=now_us;
    while (last_phys_us+100<=us) {physics(1e-4,last_phys_us); last_phys_us+=100;}
    uint32_t t=T();
    while (last_ms<t) {
        ++last_ms;
        if (last_ms%200==0) {uint8_t z=0; inject(0x700,1,&z); inject(0x702,1,&z); inject(0x703,1,&z);}
        if (last_ms%100==0) {inject(0x250,3,tof); uint8_t a[2]={aeb,tof[0]}; inject(0x050,2,a);}
        if (last_ms%50==0) {inject(0x100,3,man);
            uint8_t p2[2]={(uint8_t)(pitch_x10&255),(uint8_t)((uint16_t)pitch_x10>>8)}; inject(0x300,2,p2);}
        scen(last_ms);
    }
    if (t>60000) finish(false,"sim timeout");
}

/* ---------- helpers ---------- */
static void stop(uint8_t tok) {uint8_t d[2]={0,tok}; inject(0x030,2,d);}
static void arm(uint8_t tok) {uint8_t d[2]={1,tok}; inject(0x030,2,d);}
static void dcmd(uint8_t seq,uint16_t mm,uint8_t dir,uint8_t pmax,uint8_t pmin,uint8_t lead) {
    uint8_t d[8]={seq,(uint8_t)(mm&255),(uint8_t)(mm>>8),dir,pmax,pmin,lead,0};
    Frame f={0x150,8,{0}}; memcpy(f.data,d,8);
    if (!valid_wire(&f)) {printf("  test sent invalid 0x150\n"); _exit(2);}
    inject(0x150,8,d);
}
static bool armed(void) {return st210.data[3]&1;}
static uint8_t mst(void) {return st151.data[1];}
static uint8_t mcode(void) {return st151.data[2];}
static double real_avg(void) {return (x[0]+x[1])/2;}
static int16_t enc_mm(void) {return can_get_i16_le(st151.data+3);}
/* chuẩn: STOP lúc 600 ms, ARM lúc 650 ms */
static bool std_arm(uint32_t t) {
    if (t==600) stop(5);
    if (t==650) arm(5);
    if (t==700 && !armed()) finish(false,"ARM failed");
    return t>=700;
}

/* ---------- scenarios ---------- */
static uint16_t P_mm=100; static uint8_t P_dir=1,P_pmax=50,P_pmin=35,P_lead=5; static double P_tol=0.8;
static void sc_move(uint32_t t) {
    if (!std_arm(t)) return;
    if (t==1000) dcmd(1,P_mm,P_dir,P_pmax,P_pmin,P_lead);
    if (t>1000 && st151.data[0]==1 && mst()==DM_ABORTED) finish(false,"aborted");
    if (t>1000 && st151.data[0]==1 && mst()==DM_DONE && t>1300) {
        double want=(P_dir==1?1:-1)*P_mm/10.0, err=real_avg()-want;
        char m[200]; snprintf(m,sizeof m,"target %.1f cm, real %.2f, enc %d mm, err %+.2f cm, |L-R| %.2f, armed=%d, motor %d/%d",
            want,real_avg(),enc_mm(),err,fabs(x[0]-x[1]),armed(),applied[0],applied[1]);
        finish(fabs(err)<=P_tol && armed() && !applied[0] && !applied[1] && !motor_fault, m);
    }
}
static void sc_stop_mid(uint32_t t) {
    if (!std_arm(t)) return;
    if (t==1000) dcmd(1,300,1,60,35,5);
    if (t==1600) {if (mst()!=DM_RUN) finish(false,"not running at 1600"); stop(6);}
    if (t==1700) finish(mst()==DM_ABORTED && mcode()==DMC_STOPPED && !armed() && !applied[0] && !applied[1],
                        "STOP giữa chừng -> ABORTED/STOPPED, disarm, PWM 0");
}
static void sc_manual_override(uint32_t t) {
    if (!std_arm(t)) return;
    if (t==1000) dcmd(1,300,1,60,35,5);
    if (t==1500) {man[0]=40; man[1]=0; man[2]=1;}
    if (t==1700) finish(mst()==DM_ABORTED && mcode()==DMC_MANUAL && armed() && applied[0]==40 && applied[1]==40,
                        "chạm cần lái -> ABORTED/MANUAL, Manual tiếp quản PWM 40");
}
static void sc_not_armed(uint32_t t) {
    if (t==1000) dcmd(1,100,1,50,35,5);
    if (t==1200) finish(mst()==DM_ABORTED && mcode()==DMC_NOT_ARMED && !applied[0], "chưa ARM -> từ chối NOT_ARMED");
}
static void sc_encoder_dead(uint32_t t) {
    if (!std_arm(t)) return;
    if (t==900) sensor_dead[1]=true;
    if (t==1000) dcmd(1,300,1,60,35,5);
    if (t==2500) finish(mst()==DM_ABORTED && mcode()==DMC_NO_ENCODER && seen_sensor_fail && !armed() &&
                        !applied[0] && !applied[1],
                        "rút dây encoder phải -> FAILSAFE WHY_SENSOR, PWM 0");
}
static void sc_dupes(uint32_t t) {
    if (!std_arm(t)) return;
    if (t>=1000 && t<=3000 && t%50==0) dcmd(7,100,1,50,35,5);   /* lặp cùng frame 41 lần */
    if (t==3500) finish(mst()==DM_DONE && st151.data[0]==7 && fabs(real_avg()-10)<0.8,
                        "lặp cùng frame 0x150 -> chỉ chạy 1 lần, không chạy lại sau DONE");
}
static void sc_cancel(uint32_t t) {
    if (!std_arm(t)) return;
    if (t==1000) dcmd(1,300,1,60,35,5);
    if (t==1500) {uint8_t d[8]={2,0,0,0,0,0,0,0}; inject(0x150,8,d);}
    if (t==1600) finish(mst()==DM_ABORTED && mcode()==DMC_CANCEL && armed() && !applied[0] && !applied[1],
                        "Hủy -> ABORTED/CANCEL, vẫn ARM, PWM 0");
}
static void sc_aeb(uint32_t t) {
    if (!std_arm(t)) return;
    if (t==1000) dcmd(1,300,1,60,35,5);
    if (t==1500) tof[0]=10;
    if (t==1800) finish(st210.data[1]==ST_AEB && mst()==DM_ABORTED && !applied[0] && !applied[1],
                        "vật cản trước 10 cm -> AEB, dừng");
}
static void sc_not_still(uint32_t t) {
    if (!std_arm(t)) return;
    if (t==800) {man[0]=50; man[2]=1;}
    if (t==1300) {man[0]=0; man[2]=0;}
    if (t==1360) dcmd(1,100,1,50,35,5);
    if (t==1400 && !(mst()==DM_ABORTED && mcode()==DMC_NOT_STILL)) finish(false,"expected NOT_STILL");
    if (t==2200) {x[0]=x[1]=0; edge_idx[0]=edge_idx[1]=0; dcmd(2,100,1,50,35,5);}  /* đặt lại gốc để đo */
    if (t>2200 && st151.data[0]==2 && mst()==DM_DONE)
        finish(fabs(real_avg()-10)<0.8,"còn trôi -> NOT_STILL; chờ yên rồi gửi lại -> chạy đúng");
    if (t>2200 && st151.data[0]==2 && mst()==DM_ABORTED) finish(false,"second aborted");
}
static void sc_manual_regression(uint32_t t) {
    if (!std_arm(t)) return;
    if (t==1000) {man[0]=40; man[1]=0; man[2]=1;}
    if (t==2000) finish(applied[0]==40 && applied[1]==40 && st210.data[1]==ST_RUN && real_avg()>5,
                        "Manual cũ vẫn chạy bình thường");
}
static int phase13;
static void sc_fwd_back(uint32_t t) {
    if (!std_arm(t)) return;
    if (t==1000) dcmd(1,200,1,60,35,5);
    if (!phase13 && st151.data[0]==1 && mst()==DM_DONE && t>1100) {phase13=1; dcmd(2,200,2,60,35,5);}
    if (phase13 && st151.data[0]==2 && mst()==DM_ABORTED) finish(false,"reverse aborted");
    if (phase13 && st151.data[0]==2 && mst()==DM_DONE && t>1500)
        finish(fabs(real_avg())<1.2 && !motor_fault && armed(),"tiến 20 rồi lùi 20 -> về gần gốc, không lỗi đảo chiều");
}

volatile uint32_t encoder_edges_ok[2] __attribute__((weak)), encoder_edges_noise[2] __attribute__((weak));
static void sc_chatter(uint32_t t) {          /* LM393 dội 4 lần sau mỗi sườn, cả 2 bánh */
    if (t==1) chatter=4;
    if (!std_arm(t)) return;
    if (t==1000) dcmd(1,150,1,60,35,5);
    if (t>1000 && st151.data[0]==1 && mst()==DM_ABORTED) finish(false,"aborted");
    if (t>1300 && st151.data[0]==1 && mst()==DM_DONE) {
        char m[160]; snprintf(m,sizeof m,"dội xung 4 lần/sườn: lệnh 15 cm, thực %.2f cm, đã lọc %u xung nhiễu",
                             real_avg(),encoder_edges_noise[0]+encoder_edges_noise[1]);
        finish(fabs(real_avg()-15)<=0.8 && encoder_edges_noise[0]>50, m);
    }
}
static double travel_mark[2];
extern Ecu *sim_ecu;
static void sc_idle_noise(uint32_t t) {       /* nhiễu 30 Hz khi xe đứng yên, motor tắt */
    if (!std_arm(t)) return;
    if (t==800) {man[0]=40; man[2]=1;}
    if (t==1000) {man[0]=0; man[2]=0;}
    if (t==2000) {glitch_hz[0]=glitch_hz[1]=30; travel_mark[0]=sim_ecu->wheels.travel[0]; travel_mark[1]=sim_ecu->wheels.travel[1];}
    if (t==4000) {glitch_hz[0]=glitch_hz[1]=0;
        double d=fabs(sim_ecu->wheels.travel[0]-travel_mark[0])+fabs(sim_ecu->wheels.travel[1]-travel_mark[1]);
        if (d>0.01) finish(false,"travel tăng khi đứng yên");
        x[0]=x[1]=0; edge_idx[0]=edge_idx[1]=0; set_level(0,0); set_level(1,0);
        dcmd(3,100,1,60,35,5);}
    if (t>4000 && st151.data[0]==3 && mst()==DM_ABORTED) {char m[80]; snprintf(m,80,"bị từ chối code %u",mcode()); finish(false,m);}
    if (t>4000 && st151.data[0]==3 && mst()==DM_DONE)
        finish(fabs(real_avg()-10)<0.8,"nhiễu 30 Hz lúc đứng yên bị bỏ qua, không chặn lệnh, đi đúng 10 cm");
}
static void sc_one_side(uint32_t t) {         /* cảm biến phải nhiễu chậm 40 Hz khi đang chạy */
    if (!std_arm(t)) return;
    if (t==1000) {dcmd(1,500,1,60,35,5); glitch_hz[1]=40;}
    if (t>1000 && st151.data[0]==1 && mst()==DM_DONE) finish(false,"DONE với quãng đường sai");
    if (t>1000 && st151.data[0]==1 && mst()==DM_ABORTED)
        finish(mcode()==DMC_NO_ENCODER && !applied[0] && !applied[1],"1 bên nhiễu -> 2 bánh lệch -> dừng, báo encoder lỗi");
}

static uint8_t P_pdir=3;
static void sc_pivot(uint32_t t) {            /* quay tại chỗ 90°: cung = pi*13.5/4 = 10.6 cm */
    if (!std_arm(t)) return;
    if (t==1000) dcmd(1,106,P_pdir,60,40,5);
    if (t>1000 && st151.data[0]==1 && mst()==DM_ABORTED) {char m[60]; snprintf(m,60,"aborted code %u",mcode()); finish(false,m);}
    if (t>1300 && st151.data[0]==1 && mst()==DM_DONE) {
        double sl=P_pdir==3?-1:1, l=x[0]*sl, r=-x[1]*sl;   /* quãng đường mỗi bánh theo chiều lệnh */
        char m[160]; snprintf(m,sizeof m,"%s: bánh trái %+.2f, phải %+.2f cm (cần %s10.6 / %s10.6)",
            P_pdir==3?"quay trái":"quay phải",x[0],x[1],P_pdir==3?"-":"+",P_pdir==3?"+":"-");
        finish(fabs(l-10.6)<0.9 && fabs(r-10.6)<0.9 && armed() && !applied[0] && !applied[1],m);
    }
}
static double cx0;
static void sc_cruise(uint32_t t) {           /* mode 1: giữ 20 cm/s, rồi tắt */
    uint8_t m120[2]={1,0}, c130[2]={20,1}, off[2]={20,0};
    if (t==500) inject(0x120,2,m120);
    if (t==600) stop(5);
    if (t==620) inject(0x130,2,c130);
    if (t==650) arm(5);
    if (t==700 && !armed()) {char m[80]; snprintf(m,80,"ARM cruise thất bại: state %u reason %u",st210.data[1],st210.data[2]); finish(false,m);}
    static double c1,c2,peak; static int reach;
    if (t>700 && t<5000) {double vi=(v[0]+v[1])/2; if (vi>peak) peak=vi; if (!reach && vi>=18) reach=(int)t-650;}
    if (t==2000) cx0=real_avg();
    if (t==3500) c1=real_avg();
    if (t==5000) c2=real_avg();
    if (t==5000) {
        double v=(c2-c1)/1.5;
        printf("  info: tốc độ 2.0-3.5 s: %.1f cm/s, 3.5-5.0 s: %.1f cm/s, đỉnh %.1f cm/s, tới 18 cm/s sau %d ms\n",(c1-cx0)/1.5,v,peak,reach);
        char m[160]; snprintf(m,sizeof m,"tốc độ đặt 20 cm/s, đo %.1f cm/s, 2 bánh lệch %.2f cm, PWM %d%%/%d%%",v,fabs(x[0]-x[1]),applied[0],applied[1]);
        printf("  info: %s\n",m);
        if (fabs(v-20)>3 || fabs(x[0]-x[1])>2) finish(false,m);
        inject(0x130,2,off);
    }
    if (t==5150) finish(!armed() && !applied[0] && !applied[1],"cruise giữ 20 cm/s ±3, tắt cruise -> disarm, PWM 0");
}
static void sc_cruise_no_imu(uint32_t t) {    /* IMU lỗi: không cho ARM cruise */
    uint8_t m120[2]={1,0}, c130[2]={20,1};
    if (t==1) pitch_x10=-32768;
    if (t==500) inject(0x120,2,m120);
    if (t==600) stop(5);
    if (t==620) inject(0x130,2,c130);
    if (t==650) arm(5);
    if (t==900) finish(!armed() && !applied[0] && st210.data[2]==WHY_SENSOR,"IMU lỗi -> không ARM được cruise (WHY_SENSOR)");
}

static int run(const char *name, scenario_t s) {
    printf("%s\n",name); fflush(stdout);
    pid_t p=fork();
    if (!p) {scen=s; extern int ecu_main(void); ecu_main(); _exit(9);}
    int st; waitpid(p,&st,0);
    return WIFEXITED(st) && WEXITSTATUS(st)==0;
}
static int wire_tests(void) {
    int bad=0;
    struct {uint8_t d[8]; bool ok;} c[]={
        {{1,100,0,1,50,35,5,0},true}, {{1,0,0,0,0,0,0,0},true}, {{1,9,0,1,50,35,5,0},false},
        {{1,0x88,0x13,1,50,35,5,0},true}, {{1,0x89,0x13,1,50,35,5,0},false}, {{1,100,0,5,50,35,5,0},false}, {{1,100,0,3,50,35,5,0},true}, {{1,100,0,4,50,35,5,0},true},
        {{1,100,0,1,0,0,5,0},false}, {{1,100,0,1,50,60,5,0},false}, {{1,100,0,1,50,35,101,0},false},
        {{1,0,0,1,0,0,0,0},false}, {{1,100,0,2,100,0,0,1},false}};
    for (unsigned i=0;i<sizeof c/sizeof c[0];i++) {
        Frame f={0x150,8,{0}}; memcpy(f.data,c[i].d,8);
        if (valid_wire(&f)!=c[i].ok) {printf("  wire case %u wrong\n",i); bad++;}
    }
    Frame f={0x150,7,{1,100,0,1,50,35,5}}; if (valid_wire(&f)) {puts("  dlc 7 accepted"); bad++;}
    Frame g={0x151,7,{1,4,9,0,0,100,0}}; if (!valid_wire(&g)) {puts("  0x151 ok rejected"); bad++;}
    Frame h={0x151,7,{1,5,0,0,0,100,0}}; if (valid_wire(&h)) {puts("  0x151 bad state accepted"); bad++;}
    printf("wire validation 0x150/0x151\n  %s\n",bad?"FAIL":"PASS");
    return !bad;
}
int main(int argc,char **argv) {
    verbose=argc>1;
    int ok=0,n=0;
    n++; ok+=wire_tests();
    #define R(name,fn) do{n++; ok+=run(name,fn);}while(0)
    P_mm=100;P_dir=1;P_pmax=50;P_pmin=35;P_lead=5; R("Tiến 10 cm (PWM 35-50%, bù trớn 0.5 cm)",sc_move);
    P_mm=300;P_dir=2;P_pmax=70;P_pmin=35;P_lead=5; R("Lùi 30 cm (PWM 35-70%)",sc_move);
    P_mm=1000;P_dir=1;P_pmax=100;P_pmin=35;P_lead=5;P_tol=1.0; R("Tiến 100 cm PWM 100% (bánh phải yếu 10%)",sc_move);
    P_mm=105;P_dir=1;P_pmax=60;P_pmin=40;P_lead=5;P_tol=0.8; R("Tiến 10.5 cm",sc_move);
    R("STOP giữa chừng",sc_stop_mid);
    R("Chạm cần lái giữa chừng",sc_manual_override);
    R("Chưa ARM",sc_not_armed);
    R("Encoder phải mất xung",sc_encoder_dead);
    R("Gateway lặp lệnh",sc_dupes);
    R("Hủy",sc_cancel);
    R("AEB",sc_aeb);
    R("Xe chưa đứng yên",sc_not_still);
    R("Hồi quy Manual",sc_manual_regression);
    R("Tiến rồi lùi",sc_fwd_back);
#ifdef ENCODER_MIN_EDGE_US
    R("Nhiễu: LM393 dội xung ở mép khe",sc_chatter);
    R("Nhiễu: chân DO tự nhảy khi đứng yên",sc_idle_noise);
    R("Nhiễu: chỉ 1 cảm biến nhiễu khi đang chạy",sc_one_side);
#else
    puts("Nhiễu (3 bài): BỎ QUA - bản encoder này chưa có chống rung 2 ms (ENCODER_MIN_EDGE_US)");
    (void)sc_chatter; (void)sc_idle_noise; (void)sc_one_side;
#endif
    P_pdir=3; R("Quay trái tại chỗ 90° bằng encoder",sc_pivot);
    P_pdir=4; R("Quay phải tại chỗ 90° bằng encoder",sc_pivot);
    R("Cruise control mode 1 (encoder + IMU)",sc_cruise);
    R("Cruise khi IMU lỗi",sc_cruise_no_imu);
    printf("\n%d/%d passed\n",ok,n);
    return ok==n?0:1;
}
