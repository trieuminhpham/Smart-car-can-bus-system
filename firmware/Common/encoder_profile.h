#ifndef SMARTCAR_ENCODER_PROFILE_H
#define SMARTCAR_ENCODER_PROFILE_H
#include "../App/motion.h"
// Optional A/B encoders. Fill from measurement, then compile vehicle_encoder.c.
// Port index A=0 .. E=4. Count one rising edge of A, sample B for direction.
// Generate ALT1/GPIO inputs for A and B; the adapter owns the IRQ vector of each A port.
typedef struct {
    int a_port,a_pin,b_port,b_pin,sign;
    float cm_per_edge;
} EncoderProfile;
static const EncoderProfile profile[2]={
    {-1,-1,-1,-1,0,0.0f}, // left
    {-1,-1,-1,-1,0,0.0f}  // right
};
static const Calibration measured_control={0};
static const uint32_t no_edge_timeout_ms=0;
#endif
