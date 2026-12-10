/* Phía ECU của bài thử tích hợp: thanh ghi giả, motor, CAN, thời gian, mô hình xe. */
#define _DEFAULT_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "Sources/App/ecu.h"
#include "Sources/Services/can_port.h"
#include "Sources/HAL/ecu_board.h"
#include "Sources/HAL/hal_timebase.h"
#include "S32K144.h"
#include "interrupt_manager.h"
#include "Sources/Common/encoder_profile.h"
PORT_Type fake_ports[5]; GPIO_Type fake_gpio[5]; PCC_Type fake_pcc; LPIT_Type fake_lpit;
static isr_t handlers[5];
void INT_SYS_InstallHandler(IRQn_Type irq, isr_t h, isr_t *old) {(void)old; handlers[irq-PORTA_IRQn]=h;}
void INT_SYS_EnableIRQ(IRQn_Type irq) {(void)irq;}
void INT_SYS_DisableIRQGlobal(void) {}
void INT_SYS_EnableIRQGlobal(void) {}
uint64_t now_us;
uint32_t hal_timebase_now_ms(void) {now_us+=10; return (uint32_t)(now_us/1000);}
void hal_timebase_init(void) {}
void hal_timebase_delay_ms(uint32_t ms) {now_us+=ms*1000ULL;}
int applied[2]; int motor_fault;
bool board_init(void) {return true;}
bool board_watchdog_start(void) {return true;}
bool board_motor(int l,int r) {
    int t[2]={l,r};
    for (int i=0;i<2;i++) if (abs(t[i])>100 || applied[i]*t[i]<0) motor_fault=1;
    if (motor_fault) {applied[0]=applied[1]=0; return false;}
    applied[0]=l; applied[1]=r; return true;
}
static CanEvent rxq[1024]; static unsigned qh,qt;
static const uint16_t mbmap[19]={0x020,0x050,0x100,0x120,0x130,0x140,0x030,0x250,0x701,
    0x300,0x310,0x150,0x700,0x702,0x703,0x200,0x141,0x210,0x151};
void bridge_to_ecu(uint16_t id,uint8_t len,const uint8_t *d) {
    int mb=-1; for (int i=0;i<19;i++) if (mbmap[i]==id) mb=i;
    if (mb<0) return;                                  /* ECU không có mailbox cho ID này */
    CanEvent e={{id,len,{0}},(uint8_t)mb,(uint32_t)(now_us/1000)}; memcpy(e.frame.data,d,len);
    rxq[qh++%1024]=e;
}
bool can_port_start(void) {return true;}
void can_port_close(void) {}
bool can_port_fault(void) {return false;}
bool can_port_overflow(void) {return false;}
bool can_port_take(CanEvent *e) {if (qh==qt) return false; *e=rxq[qt++%1024]; return true;}
extern void gw_rx(uint16_t id,uint8_t len,const uint8_t *d);
int can_port_send(const Frame *f) {gw_rx(f->id,f->len,f->data); return 1;}
/* xe */
double x[2], v[2]; static long edge_idx[2]; static uint64_t last_phys_us;
static void physics(double dt) {
    static const double gain[2]={0.45,0.40}, dead=22.0;
    for (int i=0;i<2;i++) {
        double p=applied[i], vss=p>0?fmax(0,p-dead)*gain[i]:(p<0?-fmax(0,-p-dead)*gain[i]:0);
        v[i]+=(vss-v[i])*dt/(p?0.08:0.05);
        if (!p && fabs(v[i])<0.3) v[i]=0;
        x[i]+=v[i]*dt;
        long e=(long)floor(x[i]/profile[i].cm_per_edge);
        while (e!=edge_idx[i]) {
            edge_idx[i]+= e>edge_idx[i] ? 1 : -1;
            uint32_t bit=1u<<profile[i].a_pin; int port=profile[i].a_port;
            fake_gpio[port].PDIR=(edge_idx[i]&1)?(fake_gpio[port].PDIR|bit):(fake_gpio[port].PDIR&~bit);
            fake_ports[port].ISFR=bit; if (handlers[port]) handlers[port](); fake_ports[port].ISFR=0;
        }
    }
}
extern void harness_ms(uint32_t ms);
static uint32_t last_ms;
void board_watchdog_kick(void) {
    while (last_phys_us+100<=now_us) {physics(1e-4); last_phys_us+=100;}
    uint32_t t=(uint32_t)(now_us/1000);
    while (last_ms<t) harness_ms(++last_ms);
}
