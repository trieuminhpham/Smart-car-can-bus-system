#include "wheel_input.h"
#include <math.h>
#ifdef SMARTCAR_CALIBRATED_ENCODERS
static bool configured;
static float scale[2];
static SampleTime previous;
/* Cửa sổ trượt cho tốc độ lọc: 10 mẫu x 20 ms = 200 ms. Mỗi xung ~0,51 cm nên cửa sổ
 * 20 ms chỉ phân giải ~25 cm/s; 200 ms cho ~2,5 cm/s, đủ mịn để PID cruise. */
#define SPEED_WINDOW 10
static float hist_travel[SPEED_WINDOW][2];
static uint32_t hist_at[SPEED_WINDOW];
static int hist_n, hist_i;
#endif
void wheel_input_init(Calibration *c) {
    *c=(Calibration){0};
#ifdef SMARTCAR_CALIBRATED_ENCODERS
    /* Encoder hợp lệ chỉ phụ thuộc cấu hình encoder. PID của Cruise/Auto được
     * kiểm tra riêng bằng calibration_ok() trong interlock của ECU. */
    configured=vehicle_encoder_init(c,scale) &&
        isfinite(scale[0]) && isfinite(scale[1]) && scale[0]>0 && scale[1]>0;
#endif
}
void wheel_input_update(Wheels *w,uint32_t now) {
#ifdef SMARTCAR_CALIBRATED_ENCODERS
    uint32_t dt=now-previous.at;int32_t delta[2]={0,0};
    bool ok=configured && vehicle_encoder_read_delta(delta);
    w->valid=ok && previous.seen && dt>0 && dt<=60;
    previous.seen=ok;previous.at=now;
    if (w->valid) {
        float dm[2];
        for (int i=0;i<2;i++) {
            dm[i]=(float)delta[i]*scale[i];
            w->travel[i]+=dm[i];w->speed[i]=dm[i]*1000.0f/dt;
        }
        w->total_cm+=fabsf((dm[0]+dm[1])*0.5f);
        int oldest=hist_n<SPEED_WINDOW ? 0 : hist_i;
        if (hist_n) {
            uint32_t span=now-hist_at[oldest];
            for (int i=0;i<2;i++)
                w->speed_f[i]=span ? (w->travel[i]-hist_travel[oldest][i])*1000.0f/span : 0.0f;
        }
        hist_travel[hist_i][0]=w->travel[0]; hist_travel[hist_i][1]=w->travel[1];
        hist_at[hist_i]=now; hist_i=(hist_i+1)%SPEED_WINDOW;
        if (hist_n<SPEED_WINDOW) ++hist_n;
    } else {
        hist_n=hist_i=0; w->speed_f[0]=w->speed_f[1]=0.0f;
    }
#else
    w->valid=false;
#endif
    w->at=now;
}
