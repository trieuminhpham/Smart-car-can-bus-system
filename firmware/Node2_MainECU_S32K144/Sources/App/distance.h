#ifndef SMARTCAR_DISTANCE_H
#define SMARTCAR_DISTANCE_H
#include "motion.h"
/*
 * Đi thẳng đúng một quãng đường (trong Manual), vòng kín bằng encoder.
 * Chiều (B3 của 0x150): 1 tiến, 2 lùi, 3 quay trái tại chỗ, 4 quay phải tại chỗ.
 * Quay tại chỗ: 2 bánh quay ngược chiều, mỗi bánh đi đúng cung B1-2 (mm);
 * Gateway tính cung = pi * khoảng cách 2 bánh * góc / 360.
 * Lệnh 0x150 từ Gateway, trạng thái 0x151 gửi về. Xem docs/distance_move.md.
 *
 * Thuật toán mỗi tick 5 ms:
 *   s    = trung bình quãng đường 2 bánh kể từ lúc bắt đầu (cm)
 *   còn  = đích - s
 *   PWM  = PWM_min + (PWM_max - PWM_min) * min(1, (còn - bù_trớn) / DIST_SLOW_ZONE_CM)
 *          (giới hạn thêm bởi dốc tăng tốc DIST_RAMP_MS lúc khởi hành)
 *   trái = PWM - K*(s_trái - s_phải), phải = PWM + K*(s_trái - s_phải)   -> giữ xe đi thẳng
 *   Khi còn <= bù_trớn: cắt PWM, chờ 2 bánh đứng yên, báo DONE kèm quãng đường thực đo.
 */
/* Thông số tinh chỉnh trên xe thật */
#define DIST_SLOW_ZONE_CM   6.0f    /* bắt đầu giảm tốc khi còn cách đích bấy nhiêu cm */
#define DIST_RAMP_MS        300U    /* tăng tốc mềm từ PWM min lên PWM max */
#define DIST_SYNC_GAIN      6.0f    /* %PWM bù cho mỗi cm lệch giữa 2 bánh */
#define DIST_STILL_MS       150U    /* xe phải đứng yên bấy lâu mới nhận lệnh mới */
#define DIST_SETTLE_MS      200U    /* sau khi cắt PWM, 2 bánh không có xung bấy lâu = đã dừng
                                       (>= DIST_STILL_MS để bấm lệnh tiếp ngay sau "Xong") */
#define DIST_STOP_MAX_MS    1500U   /* chờ dừng tối đa */
#define DIST_MIN_SPEED_MM_S 30U     /* dùng tính timeout: 2 s + quãng đường / tốc độ này */

enum {DM_NONE, DM_RUN, DM_STOPPING, DM_DONE, DM_ABORTED};
enum {DMC_OK, DMC_NOT_ARMED, DMC_NO_ENCODER, DMC_NOT_STILL, DMC_MANUAL,
      DMC_STOPPED, DMC_CANCEL, DMC_TIMEOUT, DMC_BUSY, DMC_MODE};
typedef struct {
    uint8_t state, code, seq, pwm_max, pwm_min, lead_mm;
    int8_t sign[2];         /* chiều từng bánh: +1 tiến, -1 lùi */
    uint16_t target_mm;
    bool has_last;
    uint8_t last[8];
    float start[2], travel_cm;
    uint32_t at, stop_at, quiet_at, timeout_ms;
} DistanceMove;

bool distance_active(const DistanceMove *m);           /* đang chạy hoặc đang dừng */
bool distance_pivot(const DistanceMove *m);            /* lệnh đang chạy là quay tại chỗ */
/* Nhận frame 0x150 đã hợp lệ. false = bản lặp của lệnh vừa xử lý (bỏ qua). */
bool distance_take(DistanceMove *m, const Frame *f);
void distance_begin(DistanceMove *m, const Wheels *w, uint32_t now);
void distance_end(DistanceMove *m, uint8_t state, uint8_t code);
void distance_forget(DistanceMove *m);                 /* phiên STOP mới: quên lệnh cũ */
/* pwm[] có dấu (%). Trả về 1 khi vừa dừng hẳn (DONE), 0 các trường hợp khác. */
int distance_step(DistanceMove *m, const Wheels *w, uint32_t now, int pwm[2]);
Frame distance_status(const DistanceMove *m);          /* frame 0x151 */
#endif
