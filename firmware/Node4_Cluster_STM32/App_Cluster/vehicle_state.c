/**
 * @file    vehicle_state.c
 * @brief   Giai ma khung CAN bang Common/can_codec (+ can_codec_ext cho ban tin Common chua co).
 */
#include "vehicle_state.h"
#include "node4_config.h"
#include <string.h>

void vehicle_state_init(vehicle_state_t *vs)
{
    memset(vs, 0, sizeof(*vs));
    vs->mode = (uint8_t)DRIVE_MODE_MANUAL;
    for (uint8_t i = 0U; i < HB_NUM_NODES; i++)
    {
        vs->hb[i] = HB_UNKNOWN;
    }
}

uint8_t vehicle_state_on_frame(vehicle_state_t *vs, hb_monitor_t *hb,
                               const can_frame_t *f, uint32_t now_ms)
{
    switch (f->id)
    {
        case CAN_ID_AEB_TRIGGER:
        {
            can_msg_aeb_t m;
            if (!CAN_Unpack_AEB(f->data, f->dlc, &m)) { break; }
            bool active = (m.brake_active != 0U);           /* 0x01 = phanh, 0x00 = nha */
            uint8_t evt = (active != vs->aeb_active) ? VS_EVT_AEB_CHANGED : VS_EVT_NONE;
            vs->aeb_active      = active;
            vs->aeb_distance_cm = m.min_distance_cm;
            return evt;
        }

        case CAN_ID_MANUAL_CONTROL:
        {
            can_msg_manual_t m;
            if (!CAN_Unpack_ManualControl(f->data, f->dlc, &m)) { break; }
            vs->manual       = m;
            vs->manual_valid = true;
            vs->manual_rx_ms = now_ms;
            return VS_EVT_NONE;
        }

        case CAN_ID_AUTO_MODE_CMD:
        {
            can_msg_mode_t m;
            if (!CAN_Unpack_AutoMode(f->data, f->dlc, &m)) { break; }
            vs->mode       = m.mode;
            vs->route_id   = m.route_id;
            vs->mode_known = true;
            return VS_EVT_MODE_CMD;
        }

        case CAN_ID_CRUISE_SET:
        {
            can_msg_cruise_t m;
            if (!CAN_Unpack_CruiseSet(f->data, f->dlc, &m)) { break; }
            vs->cruise_speed_cms = m.target_speed_cms;
            vs->cruise_enabled   = (m.enable != 0U);
            vs->cruise_known     = true;
            return VS_EVT_NONE;
        }

        case CAN_ID_ODOMETRY_SPEED:
        {
            can_msg_odometry_t m;
            if (!ICD_Unpack_Odometry(f->data, f->dlc, &m)) { break; }      /* little-endian */
            vs->speed_cms = m.avg_speed_cms;
            vs->odo_cm    = m.total_dist_cm;
            vs->odo_valid = true;
            vs->odo_rx_ms = now_ms;
            return VS_EVT_NONE;
        }

        case CAN_ID_ECU_STATUS:
        {
            can_msg_ecu_status_t m;
            if (!ICD_Unpack_EcuStatus(f->data, f->dlc, &m)) { break; }
            vs->ecu       = m;
            vs->ecu_valid = true;
            vs->ecu_rx_ms = now_ms;
            return VS_EVT_NONE;
        }

        case CAN_ID_DISTANCE_OBSTACLE:
        {
            can_msg_obstacle_t m;
            if (!CAN_Unpack_Obstacle(f->data, f->dlc, &m)) { break; }
            vs->dist       = m;
            vs->dist_valid = true;
            vs->dist_rx_ms = now_ms;
            return VS_EVT_NONE;
        }

        case CAN_ID_HEARTBEAT_GW:
        case CAN_ID_HEARTBEAT_ECU:
        case CAN_ID_HEARTBEAT_ADAS:
        {
            uint8_t idx;
            uint8_t status;
            if (!can_heartbeat_node_index(f->id, &idx) ||
                !CAN_Unpack_Heartbeat(f->data, f->dlc, &status))
            {
                break;
            }
            hb_monitor_on_rx(hb, idx, status, now_ms);
            vs->hb[idx] = hb_monitor_state(hb, idx);
            return VS_EVT_HEARTBEAT;
        }

        default:
            break;
    }
    return VS_EVT_UNHANDLED;
}

bool vehicle_state_manual_fresh(const vehicle_state_t *vs, uint32_t now_ms)
{
    return vs->manual_valid && ((uint32_t)(now_ms - vs->manual_rx_ms) <= CFG_MANUAL_CMD_TIMEOUT_MS);
}

bool vehicle_state_odo_fresh(const vehicle_state_t *vs, uint32_t now_ms)
{
    return vs->odo_valid && ((uint32_t)(now_ms - vs->odo_rx_ms) <= VS_ODO_STALE_MS);
}

bool vehicle_state_ecu_fresh(const vehicle_state_t *vs, uint32_t now_ms)
{
    return vs->ecu_valid && ((uint32_t)(now_ms - vs->ecu_rx_ms) <= VS_ECU_STALE_MS);
}

bool vehicle_state_speed_valid(const vehicle_state_t *vs, uint32_t now_ms)
{
    return vehicle_state_odo_fresh(vs, now_ms) && vehicle_state_ecu_fresh(vs, now_ms) &&
           ((vs->ecu.flags & ECU_FLAG_ENCODER_VALID) != 0U);
}
