#pragma once
#include "Arduino.h"
enum { WIFI_STA, WIFI_AP, WL_CONNECTED };
struct IP { String toString() const { return String("10.0.0.2"); } };
struct WiFiT { void mode(int) {} void setSleep(bool) {} void setAutoReconnect(bool) {} void begin(const char*, const char*) {}
  int status() { return WL_CONNECTED; } IP localIP() { return {}; } bool softAP(const char*, const char*) { return true; } IP softAPIP() { return {}; } int softAPgetStationNum() { return 1; } };
extern WiFiT WiFi;
