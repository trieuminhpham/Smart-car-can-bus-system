#include "wheel_input.h"
#include <math.h>
#ifdef SMARTCAR_CALIBRATED_ENCODERS
static bool configured;
static float scale[2];
static SampleTime previous;
#endif
void wheel_input_init(Calibration *c) {
    *c=(Calibration){0};
#ifdef SMARTCAR_CALIBRATED_ENCODERS
    configured=vehicle_encoder_init(c,scale) && calibration_ok(c) &&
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
    }
#else
    w->valid=false;
#endif
    w->at=now;
}
