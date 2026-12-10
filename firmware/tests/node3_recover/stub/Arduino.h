#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
extern uint32_t fake_ms;
inline uint32_t millis() { return fake_ms; }
inline void delay(uint32_t) {}
inline void delayMicroseconds(uint32_t) {}
enum { INPUT = 0, OUTPUT = 1, INPUT_PULLUP = 5, OUTPUT_OPEN_DRAIN = 0x12, LOW = 0, HIGH = 1 };
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return HIGH; }
struct SerialT { void begin(int) {} void println(const char *s = "") { printf("    [serial] %s\n", s); }
  template <class... A> void printf(const char *f, A... a) { if (getenv("N3LOG")) ::printf(f, a...); } };
#include <stdlib.h>
extern SerialT Serial;
