#include "ecu.h"
#include "../HAL/ecu_board.h"
#include "../Services/can_port.h"
#include "../HAL/hal_timebase.h"
#include "../HAL/wheel_input.h"

static Ecu ecu;
static Frame pending_ack,last_status,last_move;
static bool hw_latched,online;
static SampleTime status_at,odom_at,hb_at,retry_at,move_at;
static void send_frame(Frame f,SampleTime *sent,uint32_t now) {
    int r=can_port_send(&f);
    if (r<0) hw_latched=true;
    if (r>0) {
        stamp(sent,now);
        if(f.id==0x210) last_status=f;
        if(f.id==0x151) last_move=f;
    }
}
int main(void) {
    ecu_init(&ecu);
    if (!board_init()) for (;;) {}
    hal_timebase_init();wheel_input_init(&ecu.cal);
    if (!board_watchdog_start()) for (;;) {}
    uint32_t tick=hal_timebase_now_ms()-5, encoder=tick-20;
    for (;;) {
        uint32_t now=hal_timebase_now_ms();
        if(now-tick<5) continue;
        if(now-tick>20) hw_latched=true;
        tick=now;
        if (online && can_port_fault()) {
            board_motor(0,0);online=false;ecu_link_reset(&ecu);
            pending_ack=(Frame){0};status_at.seen=hb_at.seen=odom_at.seen=move_at.seen=false;
            can_port_close(); stamp(&retry_at,now);
        }
        if (!online && !fresh(retry_at,now,199)) {
            online=can_port_start();stamp(&retry_at,now);
            if (!online) can_port_close();
        }
        ecu.hardware_fault=!online || hw_latched || can_port_overflow();
        if(now-encoder>=20) {wheel_input_update(&ecu.wheels,now);encoder=now;}
        if(!ecu_encoder_ok(&ecu,now)) ecu.wheels.valid=false;
        // Bound each tick. RX events carry ISR timestamps. Apply safety after every frame.
        CanEvent ev;
        for(int n=0;n<63 && online && can_port_take(&ev);n++) {
            Frame ack;
            now=hal_timebase_now_ms();
            ecu_rx(&ecu,&ev.frame,ev.mb,ev.at,now,&ack);
            ecu_tick(&ecu,now);
            if(!ecu.armed && !board_motor(0,0)) hw_latched=true;
            if(ack.len) pending_ack=ack;
        }
        now=hal_timebase_now_ms();
        ecu.hardware_fault=!online || hw_latched || can_port_overflow();
        ecu_tick(&ecu,now);
        if(!board_motor(ecu.left,ecu.right)) {
            hw_latched=ecu.hardware_fault=true;ecu_tick(&ecu,now);
        }
#ifdef SMARTCAR_CALIBRATED_ENCODERS
        vehicle_encoder_drive(ecu.left,ecu.right);
#endif
        if(online) {
            if(pending_ack.len) {
                int r=can_port_send(&pending_ack);
                if(r>0) pending_ack.len=0;
                if(r<0) hw_latched=true;
            }
            Frame status=ecu_status(&ecu);
            if(memcmp(status.data,last_status.data,5) || !fresh(status_at,now,99))
                send_frame(status,&status_at,now);
            if(!fresh(odom_at,now,49)) send_frame(ecu_odom(&ecu),&odom_at,now);
            // 0x151: khi đổi trạng thái, 50 ms khi đang đi theo quãng đường, 200 ms lúc rảnh
            Frame move=distance_status(&ecu.move);
            if(memcmp(move.data,last_move.data,3) ||
               !fresh(move_at,now,distance_active(&ecu.move)?49:199))
                send_frame(move,&move_at,now);
            if(!fresh(hb_at,now,199)) {
                Frame hb={0x701,1,{ecu.hardware_fault?2:(!ecu.wheels.valid?1:0)}};
                send_frame(hb,&hb_at,now);
            }
        }
        board_watchdog_kick();
    }
}
