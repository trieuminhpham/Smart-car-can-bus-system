#include "Node3_ADAS_Single.ino"
uint32_t fake_ms; SerialT Serial; TwoWire Wire; int g_wire_end;
bool g_side_init_ok[2] = {true, true}, g_side_read_ok[2] = {true, true}, g_side_reset[2], g_front_init_ok = true, g_front_read_ok = true;
int g_side_begin[2], g_front_begin, g_live;
esp_err_t twai_driver_install(const twai_general_config_t*, const twai_timing_config_t*, const twai_filter_config_t*) { return ESP_OK; }
esp_err_t twai_read_alerts(uint32_t*, uint32_t) { return ESP_OK; }
esp_err_t twai_get_status_info(twai_status_info_t *s) { s->state = TWAI_STATE_RUNNING; return ESP_OK; }
esp_err_t twai_initiate_recovery() { return ESP_OK; }
esp_err_t twai_start() { return ESP_OK; }
static uint8_t last702 = 99;
esp_err_t twai_transmit(const twai_message_t *m, uint32_t) { if (m->identifier == 0x702) last702 = m->data[0]; return ESP_OK; }
esp_err_t twai_receive(twai_message_t*, uint32_t) { return -1; }
static int bad;
static void check(bool ok, const char *what) { bad += !ok; printf("  %s %s\n", ok ? "PASS" : "FAIL", what); }
// chạy hệ thống tới thời điểm t: sensor task mỗi 75 ms, loop() mỗi 5 ms
static uint32_t nextSensor;
static void runTo(uint32_t t) {
  while (fake_ms < t) { fake_ms += 5; if (fake_ms >= nextSensor) { sensorStep(); nextSensor = fake_ms + 75; } loop(); }
}
int main() {
  puts("Node 3 tự khởi tạo lại cảm biến ToF");
  puts(" 1) bật nguồn, cảm biến phải lỗi khởi tạo (lỏng dây), sau đó cắm lại");
  g_side_init_ok[1] = false; fake_ms = 0; setup();
  check(!sensorReady[2] && recoverCount == 0, "lúc khởi động: right FAIL");
  runTo(2900);
  check(recoverCount == 0 && last702 == 1, "chưa tới 3 s: chưa thử lại, 0x702 = 1 (lỗi)");
  g_side_init_ok[1] = true;
  runTo(3200);
  check(recoverCount == 1 && g_wire_end == 1 && sensorReady[2], "3 s: nhả bus I2C + khởi tạo lại 1 lần, right OK");
  runTo(4500);
  check(last702 == 0 && distanceCm[0] == 80 && distanceCm[1] == 50 && distanceCm[2] == 50, "sau phục hồi: 0x702 = 0, F/L/R = 80/50/50 cm");
  puts(" 2) đang chạy tốt, cảm biến trái bị reset do sụt áp (đọc lỗi liên tục)");
  runTo(8000);   // cách lần khởi tạo lại trước > 3 s
  uint32_t r0 = recoverCount; g_side_reset[0] = true; uint32_t t0 = fake_ms;  // mất địa chỉ: chỉ khởi tạo lại mới chạy lại
  runTo(t0 + 120);
  check(distanceCm[1] == 50, "lỗi < 150 ms: giữ số cũ (FAULT_HOLD)");
  runTo(t0 + 400);
  check(distanceCm[1] == 255 && last702 == 1, "lỗi kéo dài: báo 255, 0x702 = 1");
  runTo(t0 + 900);
  check(recoverCount == r0, "chưa đủ 1 s mất số đo: chưa khởi tạo lại");
  runTo(t0 + 1300);
  check(recoverCount == r0 + 1, "mất số đo > 1 s: khởi tạo lại");
  runTo(t0 + 2000);
  check(distanceCm[1] == 50 && last702 == 0, "cảm biến trái hồi phục, 0x702 = 0");
  puts(" 3) cảm biến trước hỏng hẳn: thử lại mỗi 3 s, không dồn dập");
  r0 = recoverCount; g_front_init_ok = false; g_front_read_ok = false; t0 = fake_ms;
  runTo(t0 + 12000);
  uint32_t n = recoverCount - r0;
  check(n >= 3 && n <= 4 && last702 == 1, "12 s: khởi tạo lại 3-4 lần, vẫn báo lỗi");
  printf("    (%u lần)\n", n);
  check(g_live == 2, "không rò RAM: chỉ còn 1 bộ Dev + IO của thư viện SparkFun");
  puts(" 4) mọi thứ tốt: không khởi tạo lại");
  g_front_init_ok = g_front_read_ok = true; runTo(fake_ms + 4000); r0 = recoverCount; t0 = fake_ms;
  runTo(t0 + 20000);
  check(recoverCount == r0 && last702 == 0, "20 s chạy tốt: 0 lần khởi tạo lại");
  printf("\n%s\n", bad ? "CÓ LỖI" : "tất cả PASS");
  return bad;
}
