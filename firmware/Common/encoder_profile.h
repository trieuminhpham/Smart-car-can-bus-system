#ifndef SMARTCAR_ENCODER_PROFILE_H
#define SMARTCAR_ENCODER_PROFILE_H
#include "../App/motion.h"
/*
 * Cấu hình encoder cho Node 2 (S32K144). Chỉ vehicle_encoder.c include file này.
 *
 * Phần cứng hiện tại: 2 module cảm biến khe chữ U LM393 (1 kênh, chân DO/OUT),
 * đĩa encoder gắn trên trục motor vàng TT. Encoder 1 kênh không biết chiều quay,
 * nên chiều được lấy theo lệnh motor của chính bánh đó (giữ chiều cuối khi trôi).
 * Nếu sau này dùng encoder A/B thì điền b_port/b_pin, driver tự đọc chiều từ kênh B.
 *
 * SỬA CÁC SỐ DƯỚI ĐÂY THEO XE THẬT:
 *   - a_port/a_pin: chân MCU nối với DO của từng module (port A=0, B=1, C=2, D=3, E=4).
 *     Không dùng: PTB0/PTB1 (CAN), PTD0..PTD3 (DIR L298N), PTD15/PTD16 (PWM),
 *     PTA4/PTA5/PTC4/PTC5 (nạp/debug). Chân phải đang rảnh (MUX 0 hoặc GPIO input).
 *   - WHEEL_DIAMETER_CM: đo bằng thước kẹp.
 *   - ENCODER_SLOTS: đếm số khe trên đĩa.
 * Module LM393 cấp cùng mức điện áp với VDD của S32K144 (5 V hoặc 3,3 V) để DO không vượt VDD.
 */
#define WHEEL_DIAMETER_CM   6.5f   /* bánh vàng TT phổ biến 65 mm */
#define ENCODER_SLOTS       20     /* đĩa encoder 20 khe */
#define ENCODER_BOTH_EDGES  1      /* 1: đếm cả sườn lên và xuống (40 xung/vòng), 0: chỉ sườn lên */
#define ENCODER_FILTER      31     /* lọc nhiễu số của PORT: 31 chu kỳ LPO 128 kHz ≈ 0,24 ms */
#define ENCODER_CM_PER_EDGE (3.14159265f * WHEEL_DIAMETER_CM / \
                             (float)(ENCODER_SLOTS * (ENCODER_BOTH_EDGES ? 2 : 1)))

typedef struct {
    int a_port, a_pin;   /* chân DO của LM393 (hoặc kênh A) */
    int b_port, b_pin;   /* -1, -1: encoder 1 kênh */
    int sign;            /* +1 / -1: đảo chiều đếm (chỉ có ý nghĩa với encoder A/B) */
    float cm_per_edge;
} EncoderProfile;

static const EncoderProfile profile[2] = {
    {0, 0, -1, -1, 1, ENCODER_CM_PER_EDGE},  /* bánh trái:  PTA0 (như nhánh node2/hal-motor-encoder) */
    {0, 6, -1, -1, 1, ENCODER_CM_PER_EDGE}   /* bánh phải:  PTA6 */
};
/* Thông số cho Cruise (mode 1). Đơn vị: tốc độ cm/s, PWM %.
 *   PWM = ff*v_đặt + kp*sai_số + ki*tích_phân(sai_số) + pitch_gain*sin(độ_dốc)
 * Cách chỉnh trên xe: đặt cruise 20 cm/s trên sàn phẳng.
 *   - Lên tốc chậm / không tới: tăng ff (≈ PWM% cần để chạy v / v) hoặc ki.
 *   - Dao động, giật: giảm kp. Vượt tốc nhiều rồi mới về: giảm ki.
 *   - Lên dốc bị chậm: tăng pitch_gain (đổi dấu nếu xuống dốc lại nhanh thêm).
 * Các trường auto/turn/yaw chỉ dùng cho mode 2 (chưa dùng), điền để calibration_ok() hợp lệ. */
static const Calibration measured_control = {
    .kp = 1.5f, .ki = 4.0f, .kd = 0.0f, .ff = 2.0f, .pitch_gain = 40.0f,
    .max_speed = 60.0f, .auto_speed = 20.0f, .turn_speed = 15.0f,
    .track_cm = 13.5f, .yaw_tol_deg = 5.0f, .turn_wheel_tol_cm = 3.0f,
    .stop_speed = 2.0f, .phase_timeout_ms = 4000U
};
/* Đang cấp PWM mà quá thời gian này không có xung nào thì coi encoder lỗi (kẹt bánh/rút dây). */
static const uint32_t no_edge_timeout_ms = 500;
#endif
