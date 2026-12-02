#ifndef SMARTCAR_CAN_PORT_H
#define SMARTCAR_CAN_PORT_H
#include "../Common/wire21.h"
typedef struct {Frame frame;uint8_t mb;uint32_t at;} CanEvent;
bool can_port_start(void);
void can_port_close(void);
bool can_port_take(CanEvent *e);
bool can_port_fault(void);
bool can_port_overflow(void);
int can_port_send(const Frame *f); // 1 submitted, 0 mailbox busy, -1 error
#endif
