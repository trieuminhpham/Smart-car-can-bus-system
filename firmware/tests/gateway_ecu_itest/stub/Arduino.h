#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#define PROGMEM
class String {
 public:
  std::string s;
  String() {}
  String(const char *c) : s(c ? c : "") {}
  String(const std::string &x) : s(x) {}
  explicit String(int v) : s(std::to_string(v)) {}
  explicit String(unsigned v) : s(std::to_string(v)) {}
  explicit String(long v) : s(std::to_string(v)) {}
  explicit String(unsigned long v) : s(std::to_string(v)) {}
  explicit String(unsigned char v) : s(std::to_string((unsigned)v)) {}
  explicit String(short v) : s(std::to_string(v)) {}
  explicit String(unsigned short v) : s(std::to_string(v)) {}
  void reserve(size_t n) { s.reserve(n); }
  void trim() {}
  size_t length() const { return s.size(); }
  const char *c_str() const { return s.c_str(); }
  String &operator+=(const String &o) { s += o.s; return *this; }
  String &operator+=(const char *o) { s += o; return *this; }
  bool operator==(const char *o) const { return s == o; }
  bool operator!=(const String &o) const { return s != o.s; }
  friend String operator+(const String &a, const String &b) { return String(a.s + b.s); }
  friend String operator+(const String &a, const char *b) { return String(a.s + b); }
};
extern "C" uint64_t now_us;
inline uint32_t millis() { return (uint32_t)(now_us / 1000); }
inline void delay(uint32_t) {}
struct SerialT { void begin(int) {} template <class... A> void printf(const char *, A...) {} };
extern SerialT Serial;
