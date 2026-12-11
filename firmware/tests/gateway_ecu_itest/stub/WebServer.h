#pragma once
#include "Arduino.h"
#include <functional>
#include <map>
enum HTTPMethod { HTTP_GET, HTTP_POST };
extern std::map<std::string, std::function<void()>> g_routes;
extern std::map<std::string, std::string> g_args;
extern int g_code; extern std::string g_body;
class WebServer { public: WebServer(int) {}
  void on(const char *p, HTTPMethod, std::function<void()> f) { g_routes[p] = f; }
  void begin() {} void handleClient() {}
  void collectHeaders(const char **, size_t) {}
  void send_P(int c, const char*, const char*) { g_code = c; }
  void send(int c, const char*, const String &b) { g_code = c; g_body = b.s; }
  void sendHeader(const char*, const char*) {}
  String header(const char*) { return String("1"); }
  bool hasArg(const char *n) { return g_args.count(n) > 0; }
  String arg(const char *n) { return g_args.count(n) ? String(g_args[n]) : String(); } };
