#ifndef CAN_MESSAGES_H
#define CAN_MESSAGES_H
/* SmartCar wire contract, ICD v2.1. */
#include <stdint.h>
#define CAN_CONTRACT_VERSION "2.1"
#define CAN_BITRATE_BPS 500000U
#define CAN_ID_CRASH_EVENT (0x020U)
#define CAN_DLC_CRASH_EVENT (2U)
#define CAN_ID_RUN_CONTROL (0x030U)
#define CAN_DLC_RUN_CONTROL (2U)
#define CAN_ID_AEB_TRIGGER (0x050U)
#define CAN_DLC_AEB_TRIGGER (2U)
#define CAN_PERIOD_AEB_TRIGGER_MS (100U)
#define CAN_ID_MANUAL_CONTROL (0x100U)
#define CAN_DLC_MANUAL_CONTROL (3U)
#define CAN_PERIOD_MANUAL_CONTROL_MS (50U)
#define CAN_ID_AUTO_MODE_CMD (0x120U)
#define CAN_DLC_AUTO_MODE_CMD (2U)
#define CAN_ID_CRUISE_SET (0x130U)
#define CAN_DLC_CRUISE_SET (2U)
#define CAN_ID_ROUTE_DATA (0x140U)
#define CAN_DLC_ROUTE_DATA (8U)
#define CAN_ID_ROUTE_ACK (0x141U)
#define CAN_DLC_ROUTE_ACK (4U)
/* Đi theo quãng đường (trong Manual). Đề xuất bổ sung ICD, xem docs/distance_move.md. */
#define CAN_ID_DISTANCE_CMD (0x150U)
#define CAN_DLC_DISTANCE_CMD (8U)
#define CAN_ID_DISTANCE_STATUS (0x151U)
#define CAN_DLC_DISTANCE_STATUS (7U)
#define CAN_PERIOD_DISTANCE_STATUS_MS (50U)
#define CAN_ID_ODOMETRY_SPEED (0x200U)
#define CAN_DLC_ODOMETRY_SPEED (4U)
#define CAN_PERIOD_ODOMETRY_SPEED_MS (50U)
#define CAN_ID_ECU_STATUS (0x210U)
#define CAN_DLC_ECU_STATUS (5U)
#define CAN_PERIOD_ECU_STATUS_MS (100U)
#define CAN_ID_DISTANCE_OBSTACLE (0x250U)
#define CAN_DLC_DISTANCE_OBSTACLE (3U)
#define CAN_PERIOD_DISTANCE_OBSTACLE_MS (100U)
#define CAN_ID_INCLINE_DATA (0x300U)
#define CAN_DLC_INCLINE_DATA (2U)
#define CAN_PERIOD_INCLINE_DATA_MS (50U)
#define CAN_ID_YAW_DATA (0x310U)
#define CAN_DLC_YAW_DATA (2U)
#define CAN_PERIOD_YAW_DATA_MS (50U)
#define CAN_ID_HEARTBEAT_GW (0x700U)
#define CAN_DLC_HEARTBEAT_GW (1U)
#define CAN_PERIOD_HEARTBEAT_GW_MS (200U)
#define CAN_ID_HEARTBEAT_ECU (0x701U)
#define CAN_DLC_HEARTBEAT_ECU (1U)
#define CAN_PERIOD_HEARTBEAT_ECU_MS (200U)
#define CAN_ID_HEARTBEAT_ADAS (0x702U)
#define CAN_DLC_HEARTBEAT_ADAS (1U)
#define CAN_PERIOD_HEARTBEAT_ADAS_MS (200U)
#define CAN_ID_HEARTBEAT_BCM (0x703U)
#define CAN_DLC_HEARTBEAT_BCM (1U)
#define CAN_PERIOD_HEARTBEAT_BCM_MS (200U)
static inline int8_t can_get_i8(uint8_t u) {
    return (int8_t)(u <= 127U ? (int16_t)u : (int16_t)u - 256);
}
static inline uint16_t can_get_u16_le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static inline int16_t can_get_i16_le(const uint8_t *p) {
    uint16_t u = can_get_u16_le(p);
    return (int16_t)(u <= 32767U ? (int32_t)u : (int32_t)u - 65536);
}

#endif
