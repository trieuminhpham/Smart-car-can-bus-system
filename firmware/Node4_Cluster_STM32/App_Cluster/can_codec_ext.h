/**
 * @file    can_codec_ext.h
 * @brief   Dong goi / giai ma ban tin CAN cua Node 4 theo ICD v2.1
 *          (docs/can_network_architecture_v2_1.html, chot 01.12.2026).
 *
 *  - ICD v2.1: MOI truong nhieu byte la LITTLE-ENDIAN, so co dau dung bu hai.
 *    firmware/Common/can_codec.c hien van big-endian -> cac ban tin nhieu byte
 *    (0x200, 0x300, 0x310) Node 4 tu dong goi bang ham ICD_xxx o day.
 *    Khi Common cap nhat sang v2.1 thi chuyen sang dung ham cua Common.
 *  - Ban tin 1 byte / byte doc lap (0x050, 0x100, 0x120, 0x130) van dung Common.
 */
#ifndef CAN_CODEC_EXT_H_
#define CAN_CODEC_EXT_H_

#include <stdint.h>
#include <stdbool.h>
#include "can_messages.h"
#include "can_codec.h"

/* =========================================================================
 * 1. ID / DLC theo ICD v2.1 (Common chua co)
 * ========================================================================= */
#ifndef CAN_ID_RUN_CONTROL
#define CAN_ID_RUN_CONTROL          (0x030U) /* N1 -> N2, N4: STOP/ARM (DLC 2) */
#endif
#ifndef CAN_ID_ECU_STATUS
#define CAN_ID_ECU_STATUS           (0x210U) /* N2 -> N1, N4: trang thai ECU (DLC 5, 100 ms) */
#endif
#ifndef CAN_ID_YAW_DATA
#define CAN_ID_YAW_DATA             (0x310U) /* N4 -> N1, N2: Yaw (DLC 2, 50 ms) */
#endif

#define CAN_DLC_CRASH_EVENT         (2U)
#define CAN_DLC_AEB_TRIGGER         (2U)
#define CAN_DLC_MANUAL_CONTROL      (3U)
#define CAN_DLC_AUTO_MODE_CMD       (2U)
#define CAN_DLC_CRUISE_SET          (2U)
#define CAN_DLC_ODOMETRY_SPEED      (4U)
#define CAN_DLC_ECU_STATUS          (5U)
#define CAN_DLC_DISTANCE_OBSTACLE   (3U)
#define CAN_DLC_INCLINE_DATA        (2U)
#define CAN_DLC_YAW_DATA            (2U)
#define CAN_DLC_HEARTBEAT           (1U)

/* =========================================================================
 * 2. GIA TRI DAC BIET
 * ========================================================================= */
#define ICD_I16_INVALID             ((int16_t)-32768)  /* 0x8000: Pitch / Yaw khong hop le */
#define ICD_PITCH_X10_MAX           (900)              /* +-90.0 do */
#define ICD_YAW_X10_MIN             (-1800)            /* -180.0 do */
#define ICD_YAW_X10_MAX             (1799)             /* +179.9 do */
#define ICD_DIST_INVALID            (255U)             /* 0x050 B1, 0x250: cm khong hop le */

/* 0x703: trang thai Node 4 */
#define HB4_OK                      (0x00U)
#define HB4_IMU_ERROR               (0x01U)
#define HB4_INTERNAL_ERROR          (0x02U)

/* 0x210 ECU_STATUS */
typedef enum {
    ECU_STATE_INIT     = 0U,
    ECU_STATE_IDLE     = 1U,
    ECU_STATE_RUN      = 2U,
    ECU_STATE_AEB      = 3U,
    ECU_STATE_FAILSAFE = 4U,
    ECU_STATE_CRASH    = 5U
} ecu_state_t;

#define ECU_FLAG_ARMED              (0x01U)
#define ECU_FLAG_ENCODER_VALID      (0x02U)
#define ECU_FLAG_ROUTE_READY        (0x04U)
#define ECU_FLAG_ROUTE_DONE         (0x08U)

typedef struct {
    uint8_t mode;               /* 0 Manual, 1 Cruise, 2 Auto Map */
    uint8_t state;              /* ecu_state_t */
    uint8_t stop_reason;
    uint8_t flags;              /* ECU_FLAG_xxx */
    uint8_t token;
} can_msg_ecu_status_t;

/* =========================================================================
 * 3. KHUNG CAN TRUNG GIAN CUA NODE 4 (doc lap phan cung)
 * ========================================================================= */
typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
} can_frame_t;

/* =========================================================================
 * 4. DONG GOI (Node 4 gui) - little-endian theo ICD v2.1
 * ========================================================================= */
/** 0x020: B0 = 0xAA crash, B1 = gia toc doc AM x10 (int8, vd -2.5 g -> 0xE7) */
void ICD_Pack_Crash(uint8_t *buf, uint8_t flag, int8_t peak_x10);
/** 0x300: Pitch x10 int16 LE (ICD_I16_INVALID khi IMU khong hop le) */
void ICD_Pack_Incline(uint8_t *buf, int16_t pitch_x10);
/** 0x310: Yaw x10 int16 LE (ICD_I16_INVALID khi IMU khong hop le) */
void ICD_Pack_Yaw(uint8_t *buf, int16_t yaw_x10);
void CAN_Pack_Heartbeat(uint8_t *buf, uint8_t status);

/* =========================================================================
 * 5. GIAI MA (Node 4 nhan)
 * ========================================================================= */
/** 0x200: van toc int16 LE (cm/s, co dau), quang duong uint16 LE (cm) */
bool ICD_Unpack_Odometry(const uint8_t *buf, uint8_t dlc, can_msg_odometry_t *msg);
bool ICD_Unpack_EcuStatus(const uint8_t *buf, uint8_t dlc, can_msg_ecu_status_t *msg);
bool ICD_Unpack_Incline(const uint8_t *buf, uint8_t dlc, int16_t *pitch_x10);
bool ICD_Unpack_Yaw(const uint8_t *buf, uint8_t dlc, int16_t *yaw_x10);
bool CAN_Unpack_CruiseSet(const uint8_t *buf, uint8_t dlc, can_msg_cruise_t *msg);
bool CAN_Unpack_Obstacle(const uint8_t *buf, uint8_t dlc, can_msg_obstacle_t *msg);
bool CAN_Unpack_Heartbeat(const uint8_t *buf, uint8_t dlc, uint8_t *status);

/* =========================================================================
 * 6. TIEN ICH
 * ========================================================================= */
/** 0x700..0x703 -> 0..3 (0 = Node 1). false neu khong phai ID heartbeat */
bool    can_heartbeat_node_index(uint32_t id, uint8_t *node_idx);

/** Pitch (do) -> x10 lam tron, kep [-900, 900] */
int16_t icd_pitch_x10(float pitch_deg);
/** Yaw (do) -> x10 lam tron, kep [-1800, 1799] */
int16_t icd_yaw_x10(float yaw_deg);
/** Do lon gia toc dinh (0.1 g, duong) -> B1 cua 0x020 (am, bao hoa -128) */
int8_t  icd_crash_peak_x10(uint8_t peak_0p1g);

#endif /* CAN_CODEC_EXT_H_ */
