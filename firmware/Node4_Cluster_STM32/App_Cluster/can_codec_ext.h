/**
 * @file    can_codec_ext.h
 * @brief   Phan BO SUNG cho firmware/Common/can_codec (Common hien chi co 6 ban tin:
 *          Manual, AutoMode, AEB, Crash, Odometry, Incline).
 *
 *  - Cung kieu API CAN_Pack_xxx / CAN_Unpack_xxx va cung quy uoc BIG-ENDIAN (byte cao truoc)
 *    voi Common, de sau nay chep thang vao Common/can_codec.c.
 *  - KHI Common da co ham nao o duoi -> XOA ham do o file nay (neu khong, link se bao
 *    "multiple definition", day la tin hieu de don dep).
 *  - Cac muc danh dau DE XUAT chua duoc nhom chot.
 */
#ifndef CAN_CODEC_EXT_H_
#define CAN_CODEC_EXT_H_

#include <stdint.h>
#include <stdbool.h>
#include "can_messages.h"
#include "can_codec.h"

/* =========================================================================
 * 1. DLC (Common chi ghi trong chu thich, chua co hang so)
 * ========================================================================= */
#ifndef CAN_DLC_CRASH_EVENT
#define CAN_DLC_CRASH_EVENT         (2U)
#endif
#ifndef CAN_DLC_AEB_TRIGGER
#define CAN_DLC_AEB_TRIGGER         (2U)
#endif
#ifndef CAN_DLC_MANUAL_CONTROL
#define CAN_DLC_MANUAL_CONTROL      (3U)
#endif
#ifndef CAN_DLC_AUTO_MODE_CMD
#define CAN_DLC_AUTO_MODE_CMD       (2U)
#endif
#ifndef CAN_DLC_CRUISE_SET
#define CAN_DLC_CRUISE_SET          (2U)
#endif
#ifndef CAN_DLC_ODOMETRY_SPEED
#define CAN_DLC_ODOMETRY_SPEED      (4U)
#endif
#ifndef CAN_DLC_DISTANCE_OBSTACLE
#define CAN_DLC_DISTANCE_OBSTACLE   (3U)
#endif
#ifndef CAN_DLC_INCLINE_DATA
#define CAN_DLC_INCLINE_DATA        (2U)
#endif
#ifndef CAN_DLC_BATTERY_STATUS
#define CAN_DLC_BATTERY_STATUS      (2U)
#endif
#ifndef CAN_DLC_HEARTBEAT
#define CAN_DLC_HEARTBEAT           (1U)
#endif

/* =========================================================================
 * 2. DE XUAT - chua co trong Common/can_messages.h
 * ========================================================================= */
/* Goc Yaw cho Mode 3 (Node 2 quay 90 do theo gyro cua MPU-6050 dat tren Node 4) */
#ifndef CAN_ID_YAW_DATA
#define CAN_ID_YAW_DATA             (0x310U) /* Node 4 -> Node 2 (DLC: 4, 20ms) */
#endif
#define CAN_DLC_YAW_DATA            (4U)

/* B0 cua 0x020 = 0x00: bao Node 2 da het trang thai va cham (sau khi chon lai mode) */
#define CAN_CRASH_CLEAR_FLAG        (0x00U)

typedef struct {
    int16_t yaw_deg_x10;        /* Goc Yaw x10, quan ve [-1800, 1799], duong = quay TRAI */
    int16_t yaw_rate_dps_x10;   /* Toc do quay x10 (deg/s) */
} can_msg_yaw_t;

/* =========================================================================
 * 3. KHUNG CAN TRUNG GIAN CUA NODE 4 (doc lap phan cung)
 * ========================================================================= */
typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
} can_frame_t;

/* =========================================================================
 * 4. HAM DONG GOI / GIAI MA BO SUNG
 * ========================================================================= */
void CAN_Pack_CruiseSet(uint8_t *buf, const can_msg_cruise_t *msg);
bool CAN_Unpack_CruiseSet(const uint8_t *buf, uint8_t dlc, can_msg_cruise_t *msg);

void CAN_Pack_Obstacle(uint8_t *buf, const can_msg_obstacle_t *msg);
bool CAN_Unpack_Obstacle(const uint8_t *buf, uint8_t dlc, can_msg_obstacle_t *msg);

void CAN_Pack_Battery(uint8_t *buf, const can_msg_battery_t *msg);
bool CAN_Unpack_Battery(const uint8_t *buf, uint8_t dlc, can_msg_battery_t *msg);

void CAN_Pack_Heartbeat(uint8_t *buf, uint8_t status);
bool CAN_Unpack_Heartbeat(const uint8_t *buf, uint8_t dlc, uint8_t *status);

void CAN_Pack_Yaw(uint8_t *buf, const can_msg_yaw_t *msg);
bool CAN_Unpack_Yaw(const uint8_t *buf, uint8_t dlc, can_msg_yaw_t *msg);

/* =========================================================================
 * 5. TIEN ICH
 * ========================================================================= */
/** 0x700..0x703 -> 0..3 (0 = Node 1). false neu khong phai ID heartbeat */
bool    can_heartbeat_node_index(uint32_t id, uint8_t *node_idx);

/** Kep float * 10 vao int16 (lam tron) - dung cho goc x10 */
int16_t can_float_to_i16_x10(float v);

#endif /* CAN_CODEC_EXT_H_ */
