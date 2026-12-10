#include "can_port.h"
#include "../PTM_CAN_DRIVER/ptmcan_driver.h"
#include "../HAL/hal_timebase.h"
#include "interrupt_manager.h"
// Chỉ số mảng = số MB. MB 11: RX 0x150 DISTANCE_CMD, MB 18: TX 0x151 DISTANCE_STATUS.
#define MB_COUNT 19U
static const uint16_t ids[MB_COUNT]={0x020,0x050,0x100,0x120,0x130,0x140,0x030,0x250,0x701,
    0x300,0x310,0x150,0x700,0x702,0x703,0x200,0x141,0x210,0x151};
static const unsigned txmask=(1UL<<8)|(1UL<<15)|(1UL<<16)|(1UL<<17)|(1UL<<18);
static volatile CanEvent queue[64];
static volatile uint8_t head,tail;
static volatile bool overflow;
static void on_rx(uint8_t instance,uint8_t mb,const ptmcan_msgbuff_t *msg) {
    if(instance || mb>=MB_COUNT || !msg) return;
    uint8_t next=(head+1U)%64U;
    // Any hardware/software drop can hide an event such as crash. Require local reset.
    if(next==tail || msg->rx_overrun || ids[mb]!=msg->msg_id) {overflow=true;return;}
    CanEvent e={{(uint16_t)msg->msg_id,msg->data_len,{0}},mb,hal_timebase_now_ms()};
    memcpy(e.frame.data,msg->data,8);queue[head]=e;head=next;
}
bool can_port_start(void) {
    ptmcan_user_config_t cfg={.max_num_mb=32,.clk_src=PTMCAN_CLK_SRC_OSC,
       .bitrate=PTMCAN_BITRATE_500KBPS_8MHz,.enable_abort=true,.enable_rx_interrupt=true};
    if(PTMCAN_Init(0,&cfg)!=STATUS_SUCCESS) return false;
    PTMCAN_RegisterRxCallback(0,on_rx);
    if(PTMCAN_Stop(0)!=STATUS_SUCCESS) return false;
    for(unsigned i=0;i<MB_COUNT;i++) {
        if (!ids[i]) continue;
        status_t st=(txmask&(1UL<<i))?PTMCAN_ConfigTxMB(0,i):PTMCAN_ConfigRxMB(0,i,ids[i]);
        if(st!=STATUS_SUCCESS) return false;
    }
    return PTMCAN_ClearErrorStatus(0,PTMCAN_BOFFINT_MASK)==STATUS_SUCCESS &&
           PTMCAN_Start(0)==STATUS_SUCCESS;
}
void can_port_close(void) {
    PTMCAN_DeInit(0);
    INT_SYS_DisableIRQGlobal();head=tail=0;INT_SYS_EnableIRQGlobal();
}
bool can_port_take(CanEvent *event) {
    INT_SYS_DisableIRQGlobal();
    bool ok=head!=tail;
    if(ok) {*event=queue[tail];tail=(tail+1U)%64U;}
    INT_SYS_EnableIRQGlobal();return ok;
}
bool can_port_overflow(void) {return overflow;}
bool can_port_fault(void) {
    uint32_t esr=PTMCAN_GetErrorStatus(0);
    return (esr&CAN_ESR1_BOFFINT_MASK) || ((esr&CAN_ESR1_FLTCONF_MASK)>>CAN_ESR1_FLTCONF_SHIFT)>=2;
}
int can_port_send(const Frame *f) {
    unsigned mb=f->id==0x210?17:f->id==0x141?16:f->id==0x200?15:f->id==0x151?18:8;
    ptmcan_msgbuff_t msg={.msg_id=f->id,.data_len=f->len};
    memcpy(msg.data,f->data,f->len);
    status_t st=PTMCAN_Transmit(0,mb,&msg);
    return st==STATUS_SUCCESS ? 1 : (st==STATUS_BUSY ? 0 : -1);
}
