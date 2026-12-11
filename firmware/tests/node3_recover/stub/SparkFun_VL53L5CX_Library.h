#pragma once
#include "Wire.h"
#define VL53L5CX_NB_TARGET_PER_ZONE 1
typedef int SF_VL53L5CX_ERROR_TYPE;
typedef struct { uint8_t nb_target_detected[64]; int16_t distance_mm[64]; uint8_t target_status[64]; } VL53L5CX_ResultsData;
extern bool g_front_init_ok, g_front_read_ok; extern int g_front_begin, g_live;
struct VL53L5CX_Configuration { char buf[2000]; VL53L5CX_Configuration() { ++g_live; } ~VL53L5CX_Configuration() { --g_live; } };
struct SparkFun_VL53L5CX_IO { SparkFun_VL53L5CX_IO() { ++g_live; } ~SparkFun_VL53L5CX_IO() { --g_live; } };
struct SparkFun_VL53L5CX { VL53L5CX_Configuration *Dev; SparkFun_VL53L5CX_IO *VL53L5CX_i2c; void (*cb)(SF_VL53L5CX_ERROR_TYPE, uint32_t) = nullptr;
  void setErrorCallback(void (*f)(SF_VL53L5CX_ERROR_TYPE, uint32_t)) { cb = f; }
  bool begin(uint8_t, TwoWire &) { VL53L5CX_i2c = new SparkFun_VL53L5CX_IO(); Dev = new VL53L5CX_Configuration(); ++g_front_begin; return g_front_init_ok; } bool setResolution(int) { return true; }
  bool setRangingFrequency(int) { return true; } bool startRanging() { return true; }
  bool isDataReady() { if (!g_front_read_ok && cb) cb(1, 0); return true; }
  bool getRangingData(VL53L5CX_ResultsData *r) { if (!g_front_read_ok) return false; memset(r, 0, sizeof *r);
    r->nb_target_detected[5] = 1; r->distance_mm[5] = 800; r->target_status[5] = 5; return true; } };
