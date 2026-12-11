#pragma once
#include "Arduino.h"
extern int g_wire_end;
struct TwoWire { bool begin(int, int, uint32_t) { return true; } bool end() { ++g_wire_end; return true; } void setTimeOut(int) {} };
extern TwoWire Wire;
