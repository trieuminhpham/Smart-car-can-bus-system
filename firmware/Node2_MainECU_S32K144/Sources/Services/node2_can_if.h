/* Services/node2_can_if.h */
#ifndef NODE2_CAN_IF_H_
#define NODE2_CAN_IF_H_

#include <stdbool.h>
#include <stdint.h>
#include "can_messages.h"

bool Node2_CAN_Init(void);
bool Node2_CAN_GetManualCmd(can_msg_manual_t *out_cmd, uint32_t *out_rx_tick_ms);
void Node2_CAN_SendHeartbeat(uint8_t status_code);
void Node2_CAN_CheckAndRecoverBus(void);

#endif /* NODE2_CAN_IF_H_ */