#pragma once
#include "Wire.h"
typedef int VL53L0X_Error;
#define VL53L0X_ERROR_NONE 0
typedef struct { uint16_t RangeMilliMeter; uint8_t RangeStatus; } VL53L0X_RangingMeasurementData_t;
extern bool g_side_init_ok[2], g_side_read_ok[2], g_side_reset[2]; extern int g_side_begin[2];
struct Adafruit_VL53L0X { int idx = -1;
  bool begin(uint8_t a, bool, TwoWire *) { idx = a - 0x30; ++g_side_begin[idx]; if (g_side_init_ok[idx]) g_side_reset[idx] = false; return g_side_init_ok[idx]; }
  VL53L0X_Error rangingTest(VL53L0X_RangingMeasurementData_t *m, bool) {
    if (!g_side_read_ok[idx] || g_side_reset[idx]) return -5; m->RangeMilliMeter = 500; m->RangeStatus = 0; return 0; } };
