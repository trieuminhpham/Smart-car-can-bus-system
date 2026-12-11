#ifndef SMARTCAR_WHEEL_INPUT_H
#define SMARTCAR_WHEEL_INPUT_H
#include "../App/motion.h"
/* Encoder LM393 bật mặc định, cấu hình trong Common/encoder_profile.h.
 * Muốn tắt hẳn encoder: thêm symbol SMARTCAR_NO_ENCODERS trong Project Properties. */
#if !defined(SMARTCAR_NO_ENCODERS) && !defined(SMARTCAR_CALIBRATED_ENCODERS)
#define SMARTCAR_CALIBRATED_ENCODERS
#endif
// Implement these symbols in the board-specific binding only after calibration.
// read_delta returns signed wheel increments since last successful call.
// Return false for disconnected, ambiguous direction, missed pulses or uncertain health.
#ifdef SMARTCAR_CALIBRATED_ENCODERS
bool vehicle_encoder_init(Calibration *control,float cm_per_count[2]);
void vehicle_encoder_drive(int left,int right);
bool vehicle_encoder_read_delta(int32_t delta[2]);
#endif
void wheel_input_init(Calibration *c);
void wheel_input_update(Wheels *w,uint32_t now);
#endif
