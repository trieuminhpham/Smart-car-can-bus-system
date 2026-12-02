#include "wheel_input.h"
#ifdef SMARTCAR_CALIBRATED_ENCODERS
#include "../Common/encoder_profile.h"
#include "hal_timebase.h"
#include "S32K144.h"
#include "interrupt_manager.h"
#include <math.h>
static PORT_Type *const ports[]={PORTA,PORTB,PORTC,PORTD,PORTE};
static GPIO_Type *const gpio[]={PTA,PTB,PTC,PTD,PTE};
static const IRQn_Type irqs[]={PORTA_IRQn,PORTB_IRQn,PORTC_IRQn,PORTD_IRQn,PORTE_IRQn};
static volatile uint32_t counts[2],edges[2];
static uint32_t previous[2],previous_edges[2],last_edge[2];
static bool driving[2];
static bool valid_pin(int port,int pin) {
    if(port<0 || port>=5 || pin<0 || pin>=32) return false;
    if((port==1 && pin<=1) || (port==3 && (pin<=3 || pin==15 || pin==16))) return false;
    return true;
}
static void encoder_irq(void) {
    for(int i=0;i<2;i++){
        const EncoderProfile *p=&profile[i]; uint32_t bit=1UL<<p->a_pin;
        if(!(ports[p->a_port]->ISFR&bit)) continue;
        bool b=(gpio[p->b_port]->PDIR & (1UL<<p->b_pin))!=0;
        counts[i]+=(uint32_t)(b?p->sign:-p->sign);++edges[i];ports[p->a_port]->ISFR=bit;
    }
}
bool vehicle_encoder_init(Calibration *c,float scale[2]) {
    static const unsigned pcc[]={PCC_PORTA_INDEX,PCC_PORTB_INDEX,PCC_PORTC_INDEX,PCC_PORTD_INDEX,PCC_PORTE_INDEX};
    *c=measured_control;
    if (!calibration_ok(c) || no_edge_timeout_ms<20) return false;
    uint32_t occupied[5]={0};
    for(int i=0;i<2;i++){
        const EncoderProfile *e=&profile[i];
        if((e->sign!=1 && e->sign!=-1) || !isfinite(e->cm_per_edge) || e->cm_per_edge<=0) return false;
        for(int ch=0;ch<2;ch++){
            int port=ch?e->b_port:e->a_port,pin=ch?e->b_pin:e->a_pin;
            if(!valid_pin(port,pin) || !(PCC->PCCn[pcc[port]]&PCC_PCCn_CGC_MASK)) return false;
            uint32_t bit=1UL<<pin;
            if ((occupied[port]&bit) || (gpio[port]->PDDR&bit) ||
                (ports[port]->PCR[pin]&PORT_PCR_MUX_MASK)!=PORT_PCR_MUX(1U)) return false;
            occupied[port]|=bit;
        }
        scale[i]=e->cm_per_edge;
    }
    for(int i=0;i<2;i++){
        const EncoderProfile *p=&profile[i];PORT_Type *port=ports[p->a_port];
        INT_SYS_InstallHandler(irqs[p->a_port],encoder_irq,NULL);
        port->PCR[p->a_pin]=(port->PCR[p->a_pin]&~PORT_PCR_IRQC_MASK)|PORT_PCR_IRQC(9U);
        port->ISFR=1UL<<p->a_pin;INT_SYS_EnableIRQ(irqs[p->a_port]);
    }
    return true;
}
void vehicle_encoder_drive(int left,int right) {
    int output[2]={left,right};
    for(int i=0;i<2;i++) {
        if(output[i] && !driving[i]) last_edge[i]=hal_timebase_now_ms();
        driving[i]=output[i]!=0;
    }
}
bool vehicle_encoder_read_delta(int32_t delta[2]) {
    uint32_t c[2],n[2],now=hal_timebase_now_ms();
    INT_SYS_DisableIRQGlobal();
    for(int i=0;i<2;i++) {c[i]=counts[i];n[i]=edges[i];}
    INT_SYS_EnableIRQGlobal();
    bool ok=true;
    for(int i=0;i<2;i++) {
        uint32_t d=c[i]-previous[i];previous[i]=c[i];
        delta[i]=(int32_t)(d<=INT32_MAX?(int64_t)d:(int64_t)d-4294967296LL);
        if(n[i]!=previous_edges[i]) last_edge[i]=now;
        previous_edges[i]=n[i];
        if(driving[i] && now-last_edge[i]>no_edge_timeout_ms) ok=false;
    }
    return ok;
}
#endif
