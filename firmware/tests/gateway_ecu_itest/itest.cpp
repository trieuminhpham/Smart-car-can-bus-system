// Bài thử tích hợp: Gateway C++ thật (Node1_Gateway_3N.ino) + ECU C thật (Node 2) + mô hình xe,
// nối qua bus CAN giả. Gọi API web như trình duyệt. Mỗi kịch bản chạy trong một tiến trình riêng.
#include "gw.inc"
#include <deque>
#include <regex>
#include <functional>
#include <unistd.h>
#include <sys/wait.h>
#include <cmath>

SerialT Serial; WiFiT WiFi;
std::map<std::string, std::function<void()>> g_routes;
std::map<std::string, std::string> g_args;
int g_code; std::string g_body;

extern "C" {
void bridge_to_ecu(uint16_t id, uint8_t len, const uint8_t *d);
int ecu_main(void);
extern int applied[2];
extern double x[2];
extern int motor_fault;
}
static std::deque<twai_message_t> gwq;
extern "C" void gw_rx(uint16_t id, uint8_t len, const uint8_t *d) {
  twai_message_t m{}; m.identifier = id; m.data_length_code = len; memcpy(m.data, d, len); gwq.push_back(m);
}
esp_err_t twai_driver_install(const twai_general_config_t*, const twai_timing_config_t*, const twai_filter_config_t*) { return ESP_OK; }
esp_err_t twai_read_alerts(uint32_t *a, uint32_t) { *a = 0; return ESP_OK; }
esp_err_t twai_get_status_info(twai_status_info_t *s) { s->state = TWAI_STATE_RUNNING; return ESP_OK; }
esp_err_t twai_initiate_recovery() { return ESP_OK; }
esp_err_t twai_start() { return ESP_OK; }
esp_err_t twai_transmit(const twai_message_t *m, uint32_t) { bridge_to_ecu(m->identifier, m->data_length_code, m->data); return ESP_OK; }
esp_err_t twai_receive(twai_message_t *m, uint32_t) { if (gwq.empty()) return -1; *m = gwq.front(); gwq.pop_front(); return ESP_OK; }

// ---------- các node khác ----------
static int16_t pitch_x10 = 0; static bool imu_ok = true;
static void bus2(uint16_t id, uint8_t n, const uint8_t *d) { bridge_to_ecu(id, n, d); gw_rx(id, n, d); }
static void other_nodes(uint32_t ms) {
  if (ms % 200 == 0) { uint8_t z = 0; bus2(0x702, 1, &z); bus2(0x703, 1, &z); }
  if (ms % 50 == 0) {
    uint8_t t[3] = {120, 100, 100}; bus2(0x250, 3, t);
    uint8_t a[2] = {0, 120}; bus2(0x050, 2, a);
    int16_t p = imu_ok ? pitch_x10 : -32768;
    uint8_t pp[2] = {uint8_t(p & 255), uint8_t(uint16_t(p) >> 8)}; bus2(0x300, 2, pp);
    uint8_t yy[2] = {0, 0}; bus2(0x310, 2, yy);
  }
}
// ---------- web ----------
static std::string sidv;
static std::string call(const std::string &path, std::map<std::string, std::string> a = {}) {
  g_args = a; if (!sidv.empty()) g_args["sid"] = sidv;
  g_routes.at(path)(); return g_body;
}
static std::string jget(const std::string &j, const std::string &k) {
  std::smatch m; std::regex r("\"" + k + "\":(\\{[^}]*\\}|\"[^\"]*\"|[^,}]*)");
  return std::regex_search(j, m, r) ? m[1].str() : "";
}
static int jint(const std::string &j, const std::string &k) { std::string v = jget(j, k); return v.empty() || v == "null" ? -999 : atoi(v.c_str()); }
static bool jtrue(const std::string &j, const std::string &k) { return jget(j, k) == "true"; }
static double avg() { return (x[0] + x[1]) / 2; }
[[noreturn]] static void finish(bool ok, const std::string &m) {
  printf("  %s: %s (x L=%.2f R=%.2f, t=%u ms)\n", ok ? "PASS" : "FAIL", m.c_str(), x[0], x[1], millis()); fflush(stdout);
  _exit(ok ? 0 : 1);
}
// ---------- kịch bản ----------
typedef std::function<void(uint32_t)> Scen;
static Scen scen;
static uint32_t lastKeep, lastArm;
static std::string st;
// Trình duyệt tối giản: giữ quyền, gọi ARM khi được phép.
static void browser(uint32_t ms) {
  if (ms == 300) { std::string j = call("/api/control/acquire"); sidv = jget(j, "sid"); sidv = sidv.substr(1, sidv.size() - 2); }
  if (!sidv.empty() && ms - lastKeep >= 200) { lastKeep = ms; call("/api/control/keepalive"); }
  if (ms % 50 == 0) st = call("/api/state");
}
static void tryArm(uint32_t ms) {
  if (jtrue(st, "canArm") && !jtrue(st, "canDrive") && ms - lastArm > 300) {
    lastArm = ms; call("/api/control/arm", {{"token", jget(st, "token")}});
  }
}
extern "C" void harness_ms(uint32_t ms) {
  other_nodes(ms);
  loop();                      // Gateway.run()
  browser(ms);
  scen(ms);
  if (motor_fault) finish(false, "motor đổi chiều khi đang quay (board fault)");
  if (ms > 30000) finish(false, "timeout: " + jget(st, "message"));
}

static void sc_manual_distance_pivot(uint32_t ms) {
  static int stage = 0; static int seq = -1; static uint32_t t0;
  if (ms < 400) return;
  if (stage == 0) { tryArm(ms); if (jtrue(st, "canDrive")) { stage = 1; t0 = ms; } }
  else if (stage == 1 && ms - t0 > 300) {
    std::string r = call("/api/distance", {{"mm", "200"}, {"d", "1"}, {"pmax", "60"}, {"pmin", "35"}, {"lead", "5"}, {"token", jget(st, "token")}});
    if (g_code != 202) finish(false, "distance bị từ chối: " + r);
    seq = jint(r, "seq"); stage = 2;
  } else if (stage == 2 || stage == 4) {
    std::string d = jget(st, "dist");
    if (jint(d, "seq") == seq && jint(d, "st") == 4) finish(false, "bước bị dừng: " + d);
    if (jint(d, "seq") == seq && jint(d, "st") == 3) {
      if (stage == 4) {
        bool ok = std::fabs(x[0] + 10.6) < 1.0 && std::fabs(x[1] - 20 - 10.6) < 1.0;
        char m[200]; snprintf(m, sizeof m, "qua Gateway: tiến 20 cm rồi quay trái 90° (trái %+.1f, phải %+.1f so với sau đoạn thẳng)", x[0] - 20, x[1] - 20);
        // sau đoạn thẳng ~20 cm: bánh trái lùi ~10.6, bánh phải tiến ~10.6
        ok = std::fabs((x[0] - 20.1) + 10.6) < 1.2 && std::fabs((x[1] - 20.1) - 10.6) < 1.2;
        finish(ok && jtrue(st, "canDrive"), m);
      }
      if (std::fabs(avg() - 20) > 0.8) finish(false, "đoạn thẳng sai: " + std::to_string(avg()));
      std::string r = call("/api/distance", {{"mm", "106"}, {"d", "3"}, {"pmax", "60"}, {"pmin", "40"}, {"lead", "5"}, {"token", jget(st, "token")}});
      if (g_code != 202) finish(false, "quay bị từ chối: " + r);
      seq = jint(r, "seq"); stage = 4;
    }
  }
}
static void sc_cruise(uint32_t ms) {
  static int stage = 0; static uint32_t t0; static double x0;
  if (ms < 400) return;
  if (stage == 0 && ms == 800) {
    std::string r = call("/api/cruise", {{"on", "1"}, {"v", "20"}, {"token", jget(st, "token")}});
    if (g_code != 202) finish(false, "cruise on bị từ chối: " + r);
    stage = 1;
  } else if (stage == 1) {
    tryArm(ms);
    if (jtrue(st, "canDrive") && jint(st, "mode") == 1) { stage = 2; t0 = ms; printf("  info: ARM cruise sau %u ms\n", ms - 800); }
    if (ms > 5000) finish(false, "không ARM được cruise: " + jget(st, "message"));
  } else if (stage == 2 && ms - t0 == 2000) { x0 = avg(); stage = 3; }
  else if (stage == 3 && ms - t0 == 3500) {
    double v = (avg() - x0) / 1.5;
    printf("  info: cruise 20 cm/s: đo %.1f cm/s, web hiển thị %d cm/s, 2 bánh lệch %.2f cm\n", v, jint(st, "speed"), std::fabs(x[0] - x[1]));
    if (std::fabs(v - 20) > 3) finish(false, "tốc độ sai");
    call("/api/cruise", {{"on", "0"}, {"token", jget(st, "token")}});
    stage = 4; t0 = ms;
  } else if (stage == 4 && ms - t0 == 1500) {
    bool ok = !jtrue(st, "canDrive") && jint(st, "wantMode") == 0 && jint(st, "mode") == 0 && !applied[0] && !applied[1];
    finish(ok, "qua Gateway: bật cruise -> ARM mode 1 -> giữ 20 cm/s -> tắt -> dừng, ECU về Manual (mode " + jget(st, "mode") + ")");
  }
}
static void sc_cruise_speed_change(uint32_t ms) {
  static int stage = 0; static uint32_t t0; static double x0;
  if (ms < 400) return;
  if (stage == 0 && ms == 800) { call("/api/cruise", {{"on", "1"}, {"v", "15"}, {"token", jget(st, "token")}}); stage = 1; }
  else if (stage == 1) { tryArm(ms); if (jtrue(st, "canDrive") && jint(st, "mode") == 1) { stage = 2; t0 = ms; } }
  else if (stage == 2 && ms - t0 == 2000) {
    std::string r = call("/api/cruise", {{"on", "1"}, {"v", "30"}, {"token", jget(st, "token")}});
    if (g_code != 200) finish(false, "đổi tốc độ phải giữ ARM: " + r);
    stage = 3;
  } else if (stage == 3 && ms - t0 == 4000) { x0 = avg(); stage = 4; }
  else if (stage == 4 && ms - t0 == 5500) {
    double v = (avg() - x0) / 1.5;
    char m[160]; snprintf(m, sizeof m, "đổi tốc độ khi đang chạy 15 -> 30 cm/s không disarm, đo %.1f cm/s", v);
    finish(jtrue(st, "canDrive") && std::fabs(v - 30) < 4, m);
  }
}
static void sc_cruise_no_imu(uint32_t ms) {
  if (ms == 1) imu_ok = false;
  if (ms == 800) call("/api/cruise", {{"on", "1"}, {"v", "20"}, {"token", jget(st, "token")}});
  if (ms > 900) tryArm(ms);
  if (ms == 2500) finish(!jtrue(st, "canDrive") && jget(st, "message").find("IMU") != std::string::npos && !applied[0],
                         "IMU lỗi: Gateway chặn ARM cruise (" + jget(st, "message") + ")");
}
static void sc_stop_in_cruise(uint32_t ms) {
  static int stage = 0; static uint32_t t0;
  if (ms < 400) return;
  if (stage == 0 && ms == 800) { call("/api/cruise", {{"on", "1"}, {"v", "20"}, {"token", jget(st, "token")}}); stage = 1; }
  else if (stage == 1) { tryArm(ms); if (jtrue(st, "canDrive") && jint(st, "mode") == 1) { stage = 2; t0 = ms; } }
  else if (stage == 2 && ms - t0 == 1000) { call("/api/stop"); stage = 3; t0 = ms; }
  else if (stage == 3) {   // chờ trạng thái mới (sau STOP) rồi mới xét
    if (ms - t0 == 300 && (applied[0] || applied[1])) finish(false, "STOP không dừng motor");
    if (ms - t0 > 100 && !jtrue(st, "canDrive")) stage = 5;
  } else if (stage == 5) {
    tryArm(ms);
    if (jtrue(st, "canDrive")) finish(jint(st, "mode") == 0, "STOP khi cruise -> dừng, ARM lại vào Manual (mode " + jget(st, "mode") + ")");
    if (ms - t0 > 4000) finish(false, "không ARM lại được: " + jget(st, "message"));
  }
}
static void sc_manual_blocked_in_cruise(uint32_t ms) {
  static int stage = 0;
  if (ms < 400) return;
  if (stage == 0 && ms == 800) { call("/api/cruise", {{"on", "1"}, {"v", "20"}, {"token", jget(st, "token")}}); stage = 1; }
  else if (stage == 1) { tryArm(ms); if (jtrue(st, "canDrive") && jint(st, "mode") == 1) stage = 2; }
  else if (stage == 2) {
    std::string a = call("/api/manual", {{"v", "50"}, {"s", "0"}, {"d", "2"}, {"token", jget(st, "token")}});
    int c1 = g_code;
    std::string b = call("/api/distance", {{"mm", "100"}, {"d", "1"}, {"pmax", "50"}, {"pmin", "30"}, {"lead", "5"}, {"token", jget(st, "token")}});
    finish(c1 == 409 && g_code == 409, "đang cruise: Gateway từ chối lệnh tay và lệnh quãng đường (409)");
  }
}

static void sc_manual_drive(uint32_t ms) {   // hồi quy: lái tay qua /api/manual vẫn như cũ
  static int stage = 0; static uint32_t t0;
  if (ms < 400) return;
  if (stage == 0) { tryArm(ms); if (jtrue(st, "canDrive")) { stage = 1; t0 = ms; } }
  else if (stage == 1 && (ms - t0) % 100 == 0) {
    if (ms - t0 <= 1500) call("/api/manual", {{"v", "60"}, {"s", "0"}, {"d", "1"}, {"token", jget(st, "token")}});
    if (ms - t0 == 1000 && (applied[0] != 60 || applied[1] != 60)) finish(false, "PWM lái tay sai");
    if (ms - t0 == 2200) finish(jtrue(st, "canDrive") && !applied[0] && avg() > 10,
                                "lái tay 60% 1,5 s rồi ngừng gửi lệnh -> Gateway tự về 0, vẫn ARM");
  }
}
static int run(const char *name, Scen s) {
  printf("%s\n", name); fflush(stdout);
  pid_t p = fork();
  if (!p) { scen = s; setup(); ecu_main(); _exit(9); }
  int status; waitpid(p, &status, 0);
  return WIFEXITED(status) && WEXITSTATUS(status) == 0;
}
int main() {
  int ok = 0, n = 0;
#define R(a, b) do { n++; ok += run(a, b); } while (0)
  R("Manual: lái tay qua Gateway (hồi quy)", sc_manual_drive);
  R("Manual: lệnh quãng đường + quay tại chỗ qua Gateway", sc_manual_distance_pivot);
  R("Cruise: bật, giữ tốc độ, tắt", sc_cruise);
  R("Cruise: đổi tốc độ khi đang chạy", sc_cruise_speed_change);
  R("Cruise: IMU lỗi", sc_cruise_no_imu);
  R("Cruise: bấm STOP", sc_stop_in_cruise);
  R("Cruise: chặn lệnh tay / quãng đường", sc_manual_blocked_in_cruise);
  printf("\n%d/%d passed\n", ok, n);
  return ok == n ? 0 : 1;
}
