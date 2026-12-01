/**
 * @file    vehicle_state.h
 * @brief   Bang trang thai xe tong hop tu ban tin CAN cua Node 1/2/3 + so lieu tu do cua Node 4.
 *          Thuan logic: giai ma khung CAN nhan duoc va cap nhat trang thai.
 */
#ifndef VEHICLE_STATE_H
#define VEHICLE_STATE_H

#include <stdint.h>
#include <stdbool.h>
#include "can_codec_ext.h"
#include "heartbeat_monitor.h"

#define VS_ODO_STALE_MS     150U    /* ICD v2.1: 0x200 > 150 ms -> stale */
#define VS_ECU_STALE_MS     300U    /* ICD v2.1: 0x210 > 300 ms -> khong biet trang thai ECU */

typedef enum {
    VS_CAN_OK = 0,
    VS_CAN_WARNING,         /* Error warning / passive: thuong do khong co node nao ACK */
    VS_CAN_BUS_OFF
} vs_can_state_t;

typedef struct {
    /* ----- Tu Node 1 (Gateway) ----- */
    bool         mode_known;
    uint8_t      mode;
    uint8_t      route_id;
    bool         cruise_known;
    uint8_t      cruise_speed_cms;
    bool         cruise_enabled;
    bool         manual_valid;
    can_msg_manual_t manual;
    uint32_t     manual_rx_ms;

    /* ----- Tu Node 2 (Powertrain) ----- */
    bool         odo_valid;
    int16_t      speed_cms;
    uint16_t     odo_cm;
    uint32_t     odo_rx_ms;
    bool         ecu_valid;      /* Da nhan 0x210 ECU_STATUS */
    can_msg_ecu_status_t ecu;
    uint32_t     ecu_rx_ms;

    /* ----- Tu Node 3 (ADAS) ----- */
    bool         aeb_active;
    uint8_t      aeb_distance_cm;
    bool         dist_valid;
    can_msg_obstacle_t dist;
    uint32_t     dist_rx_ms;

    /* ----- Node 4 tu do ----- */
    bool         imu_ok;
    bool         imu_calibrating;
    float        pitch_deg;
    float        yaw_deg;
    float        yaw_rate_dps;
    bool         crash_latched;
    float        crash_peak_g;
    bool         lcd_ok;
    vs_can_state_t can_state;

    /* ----- Heartbeat Node 1..3 ----- */
    hb_state_t   hb[HB_NUM_NODES];
} vehicle_state_t;

/* Su kien tra ve tu vehicle_state_on_frame() */
#define VS_EVT_NONE             0x00U
#define VS_EVT_MODE_CMD         0x01U   /* Nhan 0x120 (chi thong tin; ICD v2.1: KHONG go latch va cham) */
#define VS_EVT_AEB_CHANGED      0x02U
#define VS_EVT_HEARTBEAT        0x04U
#define VS_EVT_UNHANDLED        0x80U

void    vehicle_state_init(vehicle_state_t *vs);

/** Xu ly 1 khung CAN nhan duoc. Tra ve bitmask VS_EVT_* */
uint8_t vehicle_state_on_frame(vehicle_state_t *vs, hb_monitor_t *hb,
                               const can_frame_t *f, uint32_t now_ms);

bool    vehicle_state_manual_fresh(const vehicle_state_t *vs, uint32_t now_ms);
bool    vehicle_state_odo_fresh(const vehicle_state_t *vs, uint32_t now_ms);
bool    vehicle_state_ecu_fresh(const vehicle_state_t *vs, uint32_t now_ms);

/** Toc do / quang duong chi hop le khi 0x200 + 0x210 moi va ECU bao encoder valid (ICD v2.1) */
bool    vehicle_state_speed_valid(const vehicle_state_t *vs, uint32_t now_ms);

#endif /* VEHICLE_STATE_H */
