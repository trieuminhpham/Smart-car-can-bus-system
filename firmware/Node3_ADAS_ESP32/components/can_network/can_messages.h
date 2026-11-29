#ifndef CAN_MESSAGES_H_
#define CAN_MESSAGES_H_

#include <stdint.h>
#include <stdbool.h>

/* =========================================================================
 * 1. DANH SACH CAN ID (11-BIT STANDARD ID - 500 KBPS)
 * ========================================================================= */
#define CAN_ID_CRASH_EVENT          (0x020U) /* Node 4 -> All: Va cham khan cap (DLC: 2) */
#define CAN_ID_AEB_TRIGGER          (0x050U) /* Node 3 -> Node 2: Phanh khan AEB (DLC: 2) */
#define CAN_ID_MANUAL_CONTROL       (0x100U) /* Node 1 -> Node 2: Lai tay vi sai (DLC: 3, 50ms) */
#define CAN_ID_AUTO_MODE_CMD        (0x120U) /* Node 1 -> Node 2: Chuyen mode lai (DLC: 2) */
#define CAN_ID_CRUISE_SET           (0x130U) /* Node 1 -> Node 2: Cai dat Cruise (DLC: 2) */
#define CAN_ID_ODOMETRY_SPEED       (0x200U) /* Node 2 -> All: Van toc & quang duong (DLC: 4, 50ms) */
#define CAN_ID_DISTANCE_OBSTACLE    (0x250U) /* Node 3 -> All: Khoang cach 3 ToF (DLC: 3, 100ms) */
#define CAN_ID_INCLINE_DATA         (0x300U) /* Node 4 -> Node 2: Goc doc Pitch (DLC: 2, 50ms) */
#define CAN_ID_BATTERY_STATUS       (0x350U) /* Node 4 -> All: Dien ap & % Pin (DLC: 2, 500ms) */
#define CAN_ID_HEARTBEAT_GW         (0x700U) /* Node 1 Heartbeat (DLC: 1, 200ms) */
#define CAN_ID_HEARTBEAT_ECU        (0x701U) /* Node 2 Heartbeat (DLC: 1, 200ms) */
#define CAN_ID_HEARTBEAT_ADAS       (0x702U) /* Node 3 Heartbeat (DLC: 1, 200ms) */
#define CAN_ID_HEARTBEAT_BCM        (0x703U) /* Node 4 Heartbeat (DLC: 1, 200ms) */

/* =========================================================================
 * 2. CAC HANG SO & ENUM DUNG CHUNG
 * ========================================================================= */
#define CAN_CRASH_MAGIC_FLAG        (0xAAU)

typedef enum {
    DRIVE_DIR_STOP    = 0U,
    DRIVE_DIR_FORWARD = 1U,
    DRIVE_DIR_REVERSE = 2U
} drive_direction_t;

typedef enum {
    DRIVE_MODE_MANUAL   = 0U,
    DRIVE_MODE_CRUISE   = 1U,
    DRIVE_MODE_AUTO_MAP = 2U
} drive_mode_t;

typedef enum {
    NODE_STATUS_OK        = 0x00U,
    NODE_STATUS_PERIPH_ER = 0x01U
} node_hb_status_t;

/* =========================================================================
 * 3. STRUCT DU LIEU UNG DUNG CHO TUNG BAN TIN
 * ========================================================================= */
typedef struct {
    uint8_t crash_flag;         /* 0xAA: Phat hien va cham manh */
    uint8_t peak_accel_01g;     /* Gia toc dinh (don vi 0.1g, vd: 25 = 2.5g) */
} can_msg_crash_t;

typedef struct {
    uint8_t brake_active;       /* 0x01: Phanh khan cap, 0x00: Nha phanh */
    uint8_t min_distance_cm;    /* Khoang cach vat can gan nhat (cm) */
} can_msg_aeb_t;

typedef struct {
    uint8_t speed_pct;          /* 0 .. 100% */
    int8_t  steer_pct;          /* -100 (Trai) .. +100 (Phai) */
    uint8_t direction;          /* drive_direction_t */
} can_msg_manual_t;

typedef struct {
    uint8_t mode;               /* drive_mode_t */
    uint8_t route_id;           /* ID lo trinh Map ao (1, 2, ...) */
} can_msg_mode_t;

typedef struct {
    uint8_t target_speed_cms;   /* Van toc muc tieu (cm/s) */
    uint8_t enable;             /* 1: Bat, 0: Tat */
} can_msg_cruise_t;

typedef struct {
    int16_t  avg_speed_cms;     /* Van toc trung binh thuc te (cm/s) */
    uint16_t total_dist_cm;     /* Tong quang duong tich luy (cm) */
} can_msg_odometry_t;

typedef struct {
    uint8_t front_cm;           /* Vat can truoc tu VL53L5CX (2 hang tren: R0, R1) */
    uint8_t left_cm;            /* Vat can trai tu VL53L0X #1 */
    uint8_t right_cm;           /* Vat can phai tu VL53L0X #2 */
    uint8_t cliff_cm;           /* Khoang cach vuc tu VL53L5CX (hang duoi cung: R3) */
    uint8_t alert_flags;        /* Bitmask canh bao: bit0=FRONT_STOP, bit1=LEFT_STOP, bit2=RIGHT_STOP, bit3=CLIFF */
} can_msg_obstacle_t;

/* Bitmask cho truong alert_flags trong can_msg_obstacle_t (CAN ID 0x250) */
#define CAN_OBS_FLAG_FRONT_STOP     (0x01U) /* Vat can truoc L5CX < 10 cm */
#define CAN_OBS_FLAG_LEFT_STOP      (0x02U) /* Vat can trai L0X#1 < 10 cm */
#define CAN_OBS_FLAG_RIGHT_STOP     (0x04U) /* Vat can phai L0X#2 < 10 cm */
#define CAN_OBS_FLAG_CLIFF_DETECT   (0x08U) /* Phat hien vuc L5CX (hang duoi > 15 cm) */

/* Ma brake_active trong can_msg_aeb_t (CAN ID 0x050) */
#define CAN_AEB_RELEASE             (0x00U) /* An toan - Nha phanh */
#define CAN_AEB_STOP_OBSTACLE       (0x01U) /* Phanh khan cap do vat can (< 10 cm) */
#define CAN_AEB_STOP_CLIFF          (0x02U) /* Phanh khan cap do phat hien vuc (> 15 cm) */

typedef struct {
    int16_t pitch_deg_x10;      /* Goc doc x10 (vd: +150 = +15.0 do) */
} can_msg_incline_t;

typedef struct {
    uint8_t voltage_01v;        /* Dien ap x10 (vd: 118 = 11.8V) */
    uint8_t soc_pct;            /* Phan tram pin 0 .. 100% */
} can_msg_battery_t;

#endif /* CAN_MESSAGES_H_ */