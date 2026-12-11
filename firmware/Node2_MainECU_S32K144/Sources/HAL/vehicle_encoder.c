#include "wheel_input.h"
#ifdef SMARTCAR_CALIBRATED_ENCODERS
#include "../Common/encoder_profile.h"
#include "hal_timebase.h"
#include "S32K144.h"
#include "interrupt_manager.h"
#include <math.h>
/*
 * Encoder bánh xe qua ngắt PORT.
 * - Encoder 1 kênh (LM393, b_port < 0): mỗi sườn trên chân DO là một xung; chiều quay
 *   lấy theo dấu lệnh PWM gần nhất khác 0 của bánh đó (trôi sau khi cắt PWM vẫn đếm đúng chiều).
 * - Encoder A/B: ngắt sườn lên kênh A, đọc kênh B để biết chiều (như bản cũ).
 * Chống nhiễu: bộ lọc số của PORT chặn gai ngắn hơn ~0,24 ms; với encoder 1 kênh đếm 2 sườn,
 * ISR chỉ đếm khi mức chân thực sự đổi so với lần đếm trước (bỏ cặp gai lên-xuống).
 */
static PORT_Type *const ports[]={PORTA,PORTB,PORTC,PORTD,PORTE};
static GPIO_Type *const gpio[]={PTA,PTB,PTC,PTD,PTE};
static const IRQn_Type irqs[]={PORTA_IRQn,PORTB_IRQn,PORTC_IRQn,PORTD_IRQn,PORTE_IRQn};
static const unsigned pcc[]={PCC_PORTA_INDEX,PCC_PORTB_INDEX,PCC_PORTC_INDEX,PCC_PORTD_INDEX,PCC_PORTE_INDEX};
static volatile uint32_t counts[2],edges[2];
static volatile int8_t heading[2];          /* +1 tiến, -1 lùi, 0 chưa chạy lần nào */
static volatile uint8_t level[2];           /* mức chân DO đã đếm gần nhất */
static uint32_t previous[2],previous_edges[2],last_edge[2];
static bool driving[2];
static bool valid_pin(int port,int pin) {
    if(port<0 || port>=5 || pin<0 || pin>=32) return false;
    if(port==0 && (pin==4 || pin==5)) return false;                       /* SWD_DIO, RESET */
    if(port==1 && pin<=1) return false;                                   /* CAN0 */
    if(port==2 && (pin==4 || pin==5)) return false;                       /* SWD_CLK, JTAG */
    if(port==3 && (pin<=3 || pin==15 || pin==16)) return false;           /* DIR + PWM motor */
    return true;
}
static bool single(const EncoderProfile *p) {return p->b_port<0;}
static void encoder_irq(void) {
    for(int i=0;i<2;i++){
        const EncoderProfile *p=&profile[i]; uint32_t bit=1UL<<p->a_pin;
        if(!(ports[p->a_port]->ISFR&bit)) continue;
        ports[p->a_port]->ISFR=bit;
        int step;
        if(single(p)) {
            uint8_t now=(uint8_t)((gpio[p->a_port]->PDIR>>p->a_pin)&1U);
            if(ENCODER_BOTH_EDGES && now==level[i]) continue;   /* mức không đổi: gai nhiễu */
            level[i]=now; step=heading[i];
        }
        else step=((gpio[p->b_port]->PDIR & (1UL<<p->b_pin))!=0) ? p->sign : -p->sign;
        counts[i]+=(uint32_t)step; ++edges[i];
    }
}
/* Chân phải rảnh: MUX 0 (tắt) hoặc 1 (GPIO) và không bị cấu hình làm output. */
static bool claim(int port,int pin,uint32_t occupied[5]) {
    uint32_t bit=1UL<<pin;
    if(!valid_pin(port,pin) || (occupied[port]&bit)) return false;
    PCC->PCCn[pcc[port]]|=PCC_PCCn_CGC_MASK;
    uint32_t mux=(ports[port]->PCR[pin]&PORT_PCR_MUX_MASK)>>PORT_PCR_MUX_SHIFT;
    if(mux>1U || (gpio[port]->PDDR&bit)) return false;
    occupied[port]|=bit;
    return true;
}
static void setup_input(int port,int pin,unsigned irqc) {
    PORT_Type *p=ports[port]; uint32_t bit=1UL<<pin;
    gpio[port]->PDDR&=~bit;
    p->PCR[pin]=PORT_PCR_MUX(1U)|PORT_PCR_PE_MASK|PORT_PCR_PS_MASK|PORT_PCR_PFE_MASK|PORT_PCR_IRQC(irqc);
    if(ENCODER_FILTER>0) {
        if(!p->DFER) {p->DFCR=PORT_DFCR_CS(1U);p->DFWR=PORT_DFWR_FILT(ENCODER_FILTER);}
        p->DFER|=bit;
    }
    p->ISFR=bit;
}
bool vehicle_encoder_init(Calibration *c,float scale[2]) {
    *c=measured_control;   /* Cruise/Auto tự kiểm tra calibration_ok(); encoder không phụ thuộc */
    if (no_edge_timeout_ms<20) return false;
    uint32_t occupied[5]={0};
    for(int i=0;i<2;i++){
        const EncoderProfile *e=&profile[i];
        if(!isfinite(e->cm_per_edge) || e->cm_per_edge<=0) return false;
        if(!claim(e->a_port,e->a_pin,occupied)) return false;
        if(!single(e) && ((e->sign!=1 && e->sign!=-1) || !claim(e->b_port,e->b_pin,occupied))) return false;
        scale[i]=e->cm_per_edge;
    }
    INT_SYS_DisableIRQGlobal();
    for(int i=0;i<2;i++){
        const EncoderProfile *p=&profile[i];
        /* IRQC 9 = sườn lên, 11 = cả hai sườn */
        setup_input(p->a_port,p->a_pin,(single(p) && ENCODER_BOTH_EDGES) ? 11U : 9U);
        if(!single(p)) setup_input(p->b_port,p->b_pin,0U);
        counts[i]=edges[i]=0; heading[i]=0;
        level[i]=(uint8_t)((gpio[p->a_port]->PDIR>>p->a_pin)&1U);
        previous[i]=previous_edges[i]=0; last_edge[i]=hal_timebase_now_ms();
    }
    for(int i=0;i<2;i++){
        INT_SYS_InstallHandler(irqs[profile[i].a_port],encoder_irq,NULL);
        INT_SYS_EnableIRQ(irqs[profile[i].a_port]);
    }
    INT_SYS_EnableIRQGlobal();
    return true;
}
void vehicle_encoder_drive(int left,int right) {
    int output[2]={left,right};
    for(int i=0;i<2;i++) {
        if(output[i] && !driving[i]) last_edge[i]=hal_timebase_now_ms();
        driving[i]=output[i]!=0;
        if(output[i]) heading[i]=output[i]>0 ? 1 : -1;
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
