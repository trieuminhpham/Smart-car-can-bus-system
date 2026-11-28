/**
 * @file    heartbeat_monitor.h
 * @brief   Giam sat nhip tim Node 1..3 (0x700..0x702). Qua timeout -> OFFLINE. Thuan logic.
 */
#ifndef HEARTBEAT_MONITOR_H
#define HEARTBEAT_MONITOR_H

#include <stdint.h>
#include <stdbool.h>

#define HB_NUM_NODES    3U      /* Node 1 (GW), Node 2 (ECU), Node 3 (ADAS) */

typedef enum {
    HB_UNKNOWN = 0,     /* Vua khoi dong, chua het thoi gian cho */
    HB_OK,              /* Co nhip tim, status = 0x00 */
    HB_FAULT,           /* Co nhip tim nhung status != 0x00 (node bao loi ngoai vi) */
    HB_OFFLINE          /* Qua timeout khong nhan duoc nhip tim */
} hb_state_t;

typedef struct {
    uint32_t   last_ms;
    uint8_t    status;
    bool       seen;
    hb_state_t state;
} hb_node_t;

typedef struct {
    hb_node_t node[HB_NUM_NODES];
    uint32_t  timeout_ms;
} hb_monitor_t;

void hb_monitor_init(hb_monitor_t *m, uint32_t timeout_ms, uint32_t now_ms);

/** Goi khi nhan duoc heartbeat. node_idx: 0 = Node 1 ... 2 = Node 3 */
void hb_monitor_on_rx(hb_monitor_t *m, uint8_t node_idx, uint8_t status, uint32_t now_ms);

/** Goi dinh ky. Tra ve bitmask cac node VUA chuyen tu OK/FAULT sang OFFLINE (bit0 = Node 1). */
uint8_t hb_monitor_tick(hb_monitor_t *m, uint32_t now_ms);

hb_state_t hb_monitor_state(const hb_monitor_t *m, uint8_t node_idx);

#endif /* HEARTBEAT_MONITOR_H */
