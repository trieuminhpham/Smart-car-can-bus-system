/**
 * @file    heartbeat_monitor.c
 */
#include "heartbeat_monitor.h"
#include <string.h>

void hb_monitor_init(hb_monitor_t *m, uint32_t timeout_ms, uint32_t now_ms)
{
    memset(m, 0, sizeof(*m));
    m->timeout_ms = timeout_ms;
    for (uint8_t i = 0U; i < HB_NUM_NODES; i++)
    {
        m->node[i].last_ms = now_ms;    /* Tinh thoi gian cho tu luc khoi dong */
        m->node[i].state   = HB_UNKNOWN;
    }
}

void hb_monitor_on_rx(hb_monitor_t *m, uint8_t node_idx, uint8_t status, uint32_t now_ms)
{
    if (node_idx >= HB_NUM_NODES) { return; }
    hb_node_t *n = &m->node[node_idx];
    n->last_ms = now_ms;
    n->status  = status;
    n->seen    = true;
    n->state   = (status == 0x00U) ? HB_OK : HB_FAULT;
}

uint8_t hb_monitor_tick(hb_monitor_t *m, uint32_t now_ms)
{
    uint8_t newly_offline = 0U;

    for (uint8_t i = 0U; i < HB_NUM_NODES; i++)
    {
        hb_node_t *n = &m->node[i];
        /* Phep tru so khong dau an toan khi bo dem ms bi tran (sau ~49 ngay) */
        if ((uint32_t)(now_ms - n->last_ms) > m->timeout_ms)
        {
            if ((n->state == HB_OK) || (n->state == HB_FAULT))
            {
                newly_offline |= (uint8_t)(1U << i);
            }
            n->state = HB_OFFLINE;
        }
    }
    return newly_offline;
}

hb_state_t hb_monitor_state(const hb_monitor_t *m, uint8_t node_idx)
{
    if (node_idx >= HB_NUM_NODES) { return HB_UNKNOWN; }
    return m->node[node_idx].state;
}
