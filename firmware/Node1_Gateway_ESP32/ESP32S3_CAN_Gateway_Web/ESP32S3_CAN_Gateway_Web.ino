/*
  ESP32-S3 CAN Gateway & Web Dashboard (Node 1)  -- v4: REAL CAN (TWAI) + TEST/FAULT INJECTION + AUTO MAP
  - Board: ESP32S3 Dev Module, USB CDC On Boot: Enabled, Port: COM12
  - WiFi: STA (hotspot laptop).
  - CAN: TWAI that @500kbps, 11-bit ID, TX=GPIO5, RX=GPIO4 -> SN65HVD230 (3.3V).
  - Bam theo can_network_architecture.html (ma tran CAN 0x020..0x703).

  He thong hien tai: Node 1 (ESP32-S3) + Node 2 (S32K144) la that.
  Node 3 (ADAS/ToF) va Node 4 (Cluster/IMU) CHUA co -> co the MO PHONG tren web:
    * Mo phong chi dua vao parser cua gateway (de xem dashboard), HOAC
    * Bat "Phat khung gia len bus CAN that" de ESP32-S3 giong Node 3/4 phat 0x250/0x050/0x702/0x300/0x350/0x703/0x020
      cho S32K144 (vi S32K144 co failsafe: mat heartbeat Node 3 > 500ms se ve toc do 0).
  CANH BAO: khi chay that, slider Manual dieu khien dong co that. Co watchdog web (mat ket noi web -> dung xe).
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// =========================
// User configuration
// =========================
const char* WIFI_SSID = "Xiaomi";   // <-- change to laptop hotspot SSID
const char* WIFI_PASS = "34567890"; // <-- change to laptop hotspot password

#define CAN_TX_PIN 5
#define CAN_RX_PIN 4
#define CAN_USE_TWAI 1   // 1 = CAN that; 0 = chi log ra Serial

#if CAN_USE_TWAI
#include "driver/twai.h"
#endif

// =========================
// CAN IDs (theo ma tran CAN trong tai lieu kien truc)
// =========================
static const uint32_t CAN_ID_CRASH_EVENT      = 0x020; // Node 4, event, DLC2: B0=0xAA, B1=gia toc dinh (int8, 0.1g)
static const uint32_t CAN_ID_AEB_TRIGGER      = 0x050; // Node 3, event, DLC2: B0=0x01 phanh/0x00 nha, B1=khoang cach cm
static const uint32_t CAN_ID_MANUAL_CONTROL   = 0x100; // Node 1, 50ms, DLC3: V(0-100), Steer(int8), Dir(0/1/2)
static const uint32_t CAN_ID_AUTO_MODE_CMD    = 0x120; // Node 1, event, DLC2: Mode, Route
static const uint32_t CAN_ID_CRUISE_SET       = 0x130; // Node 1, event, DLC2: speed cm/s, enable
static const uint32_t CAN_ID_ODOMETRY_SPEED   = 0x200; // Node 2, 50ms, DLC4: speed(u16 cm/s), dist(u16 cm)
static const uint32_t CAN_ID_DISTANCE_OBST    = 0x250; // Node 3, 100ms, DLC3: front,left,right (cm)
static const uint32_t CAN_ID_INCLINE_DATA     = 0x300; // Node 4, 50ms, DLC2: pitch (int16, 0.1 deg)
static const uint32_t CAN_ID_BATTERY_STATUS   = 0x350; // Node 4, 500ms, DLC2: V*10, %
static const uint32_t CAN_ID_HEARTBEAT_N1     = 0x700; // 200ms, DLC1
static const uint32_t CAN_ID_HEARTBEAT_N2     = 0x701;
static const uint32_t CAN_ID_HEARTBEAT_N3     = 0x702;
static const uint32_t CAN_ID_HEARTBEAT_N4     = 0x703;
// MO RONG (khong co trong ma tran goc): truyen noi dung route Auto Map. Doi ID/format cho khop Node 2 neu can.
static const uint32_t CAN_ID_ROUTE_DATA       = 0x140;

// Timings
static const uint32_t MANUAL_TX_INTERVAL_MS    = 50;
static const uint32_t HEARTBEAT_TX_INTERVAL_MS = 200;
static const uint32_t HEARTBEAT_TIMEOUT_MS     = 600;
static const uint32_t EVT_REPEAT_GAP_MS        = 50;   // gui lap ban tin event (0x120/0x130) de tang do tin cay
static const uint8_t  EVT_REPEAT_COUNT         = 2;    // so lan gui lai them
static const uint32_t WEB_WATCHDOG_MS          = 3000; // mat ket noi web khi dang chay Manual -> dung xe

// Telemetry stale timeouts (~3x chu ky)
static const uint32_t ODOM_TIMEOUT_MS  = 150;
static const uint32_t PITCH_TIMEOUT_MS = 150;
static const uint32_t TOF_TIMEOUT_MS   = 300;
static const uint32_t BATT_TIMEOUT_MS  = 1500;

// Nguong theo tai lieu: can < 15cm -> AEB, nha phanh khi can > 30cm
static const uint8_t DANGER_FRONT_CM = 15;
static const uint8_t AEB_RELEASE_CM  = 30;
static const uint8_t DANGER_SIDE_CM  = 15;
static const uint8_t TOF_INVALID     = 255;

// =========================
// Types / State
// =========================
enum DriveMode : uint8_t { MODE_MANUAL = 0, MODE_CRUISE = 1, MODE_AUTO_MAP = 2 };
enum DirectionCmd : uint8_t { DIR_STOP = 0, DIR_FWD = 1, DIR_REV = 2 };

struct ControlState {
  DriveMode mode = MODE_MANUAL;
  uint8_t routeId = 1;
  uint8_t vTargetPct = 0;
  int8_t  steer = 0;
  DirectionCmd direction = DIR_STOP;
  uint8_t cruiseSpeedCmS = 30;
  uint8_t cruiseEnable = 0;
};

struct TelemetryState {
  uint16_t speedCmS = 0;
  uint16_t distanceCm = 0;
  bool hasOdom = false;
  uint32_t odomMs = 0;

  float batteryVoltage = 11.8f;
  uint8_t batteryPct = 85;
  bool hasBattery = false;
  uint32_t battMs = 0;

  uint8_t tofFrontCm = 255;
  uint8_t tofLeftCm = 255;
  uint8_t tofRightCm = 255;
  bool hasTof = false;
  uint32_t tofMs = 0;

  float pitchDeg = 0.0f;
  bool hasPitch = false;
  uint32_t pitchMs = 0;

  bool aebActive = false;
  uint8_t aebDistanceCm = 255;
  bool hasAeb = false;
  uint32_t aebMs = 0;

  bool crashDetected = false;
  int8_t crashPeakAccel = 0;
  bool hasCrash = false;
  uint32_t crashMs = 0;
};

struct NodeHeartbeat {
  uint8_t status = 0xFF;
  uint32_t lastRxMs = 0;
  bool seen = false;
};

ControlState control;
TelemetryState telem;
NodeHeartbeat hb[4];
uint32_t lastManualTxMs = 0;
uint32_t lastHeartbeatTxMs = 0;

bool failsafeEnable = false;      // cam bien loi -> cat lenh chay (test)
bool failsafeActive = false;
bool webWatchdogEnable = true;    // mat ket noi web khi dang chay Manual -> dung xe
uint32_t lastWebMs = 0;
bool logRxFrames = false;         // log moi frame RX (that + mo phong)
bool logTxPeriodic = false;       // log 0x100/0x700 dinh ky
bool txQuiet = false;             // tam tat log TX

// Event repeat (0x120 / 0x130)
uint8_t evt120Left = 0;
uint8_t evt130Left = 0;
uint32_t evtLastMs = 0;

// CAN driver status (cho web)
bool canReady = false;
uint8_t canStateCode = 255;       // 0 stopped, 1 running, 2 bus-off, 3 recovering, 255 n/a
uint32_t canTxOk = 0, canTxFail = 0, canRxCount = 0, canBusOffCount = 0;
uint32_t canTec = 0, canRec = 0, canMsgsToTx = 0, canRxMissed = 0;

WebServer server(80);

// =========================
// Utility helpers
// =========================
int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
float clampF(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
const char* jb(bool b) { return b ? "true" : "false"; }

const char* modeName(DriveMode m) {
  switch (m) {
    case MODE_MANUAL: return "MANUAL";
    case MODE_CRUISE: return "CRUISE";
    case MODE_AUTO_MAP: return "AUTO_MAP";
    default: return "UNKNOWN";
  }
}
const char* dirName(DirectionCmd d) {
  switch (d) {
    case DIR_STOP: return "STOP";
    case DIR_FWD:  return "FWD";
    case DIR_REV:  return "REV";
    default: return "?";
  }
}

// =========================
// CAN / TWAI
// =========================
void canLogFrame(const char* prefix, uint32_t id, const uint8_t* data, uint8_t len) {
  Serial.printf("[CAN %s] ID=0x%03lX DLC=%u Data:", prefix, (unsigned long)id, len);
  for (uint8_t i = 0; i < len; i++) Serial.printf(" %02X", data[i]);
  Serial.println();
}

bool canInit() {
#if CAN_USE_TWAI
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  g_config.tx_queue_len = 32;
  g_config.rx_queue_len = 64;
  g_config.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED | TWAI_ALERT_ERR_PASS | TWAI_ALERT_ERR_ACTIVE;
  twai_timing_config_t  t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    Serial.println("[CAN] twai_driver_install FAILED");
    return false;
  }
  if (twai_start() != ESP_OK) {
    Serial.println("[CAN] twai_start FAILED");
    return false;
  }
  canReady = true;
  Serial.printf("[CAN] TWAI started @500kbps (TX=GPIO%d RX=GPIO%d)\n", CAN_TX_PIN, CAN_RX_PIN);
  return true;
#else
  Serial.println("[CAN] TWAI disabled (CAN_USE_TWAI=0): frames are only logged to Serial.");
  return false;
#endif
}

bool canSendFrame(uint32_t id, const uint8_t* data, uint8_t len) {
  if (!txQuiet) canLogFrame("TX", id, data, len);
#if CAN_USE_TWAI
  if (!canReady) { canTxFail++; return false; }
  twai_message_t msg = {};
  msg.identifier = id;
  msg.extd = 0;
  msg.rtr = 0;
  msg.data_length_code = len;
  for (uint8_t i = 0; i < len && i < 8; i++) msg.data[i] = data[i];
  esp_err_t err = twai_transmit(&msg, 0);   // khong chan loop
  if (err != ESP_OK) {
    canTxFail++;
    static uint32_t lastErrLog = 0;
    if (millis() - lastErrLog > 1000) {
      lastErrLog = millis();
      Serial.printf("[CAN] twai_transmit failed: %s\n", esp_err_to_name(err));
    }
    return false;
  }
  canTxOk++;
  return true;
#else
  return true;
#endif
}

void canProcessRxFrame(uint32_t id, const uint8_t* data, uint8_t len) {
  uint32_t now = millis();
  switch (id) {
    case CAN_ID_CRASH_EVENT:
      if (len >= 2) {
        telem.crashDetected = (data[0] == 0xAA);
        telem.crashPeakAccel = (int8_t)data[1];
        telem.hasCrash = true;
        telem.crashMs = now;
      }
      break;

    case CAN_ID_AEB_TRIGGER:
      if (len >= 2) {
        telem.aebActive = (data[0] == 0x01);
        telem.aebDistanceCm = data[1];
        telem.hasAeb = true;
        telem.aebMs = now;
      }
      break;

    case CAN_ID_ODOMETRY_SPEED: // little-endian (Cortex-M4 cua S32K144 la little-endian)
      if (len >= 4) {
        telem.speedCmS   = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
        telem.distanceCm = (uint16_t)data[2] | ((uint16_t)data[3] << 8);
        telem.hasOdom = true;
        telem.odomMs = now;
      }
      break;

    case CAN_ID_DISTANCE_OBST:
      if (len >= 3) {
        telem.tofFrontCm = data[0];
        telem.tofLeftCm  = data[1];
        telem.tofRightCm = data[2];
        telem.hasTof = true;
        telem.tofMs = now;
      }
      break;

    case CAN_ID_INCLINE_DATA:
      if (len >= 2) {
        int16_t raw = (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
        telem.pitchDeg = raw / 10.0f;
        telem.hasPitch = true;
        telem.pitchMs = now;
      }
      break;

    case CAN_ID_BATTERY_STATUS:
      if (len >= 2) {
        telem.batteryVoltage = data[0] * 0.1f;
        telem.batteryPct = data[1];
        telem.hasBattery = true;
        telem.battMs = now;
      }
      break;

    case CAN_ID_HEARTBEAT_N1:
    case CAN_ID_HEARTBEAT_N2:
    case CAN_ID_HEARTBEAT_N3:
    case CAN_ID_HEARTBEAT_N4: {
      int idx = (int)(id - CAN_ID_HEARTBEAT_N1);
      if (idx >= 0 && idx < 4 && len >= 1) {
        hb[idx].status = data[0];
        hb[idx].lastRxMs = now;
        hb[idx].seen = true;
      }
      break;
    }
    default: break;
  }
}

void canReceivePoll() {
#if CAN_USE_TWAI
  if (!canReady) return;
  twai_message_t msg;
  int guard = 0;
  while (guard++ < 32 && twai_receive(&msg, 0) == ESP_OK) {
    if (msg.rtr || msg.extd) continue;
    canRxCount++;
    if (logRxFrames) canLogFrame("RX", msg.identifier, msg.data, msg.data_length_code);
    canProcessRxFrame(msg.identifier, msg.data, msg.data_length_code);
  }
#endif
}

// Xu ly alert (bus-off/recovery) + cap nhat trang thai driver cho web
void canService(uint32_t now) {
#if CAN_USE_TWAI
  if (!canReady) return;
  uint32_t alerts = 0;
  while (twai_read_alerts(&alerts, 0) == ESP_OK) {
    if (alerts & TWAI_ALERT_BUS_OFF) {
      canBusOffCount++;
      Serial.println("[CAN] BUS-OFF -> initiate recovery");
      twai_initiate_recovery();
    }
    if (alerts & TWAI_ALERT_BUS_RECOVERED) {
      Serial.println("[CAN] Bus recovered -> restart");
      twai_start();
    }
    if (alerts & TWAI_ALERT_ERR_PASS) {
      Serial.println("[CAN] ERROR-PASSIVE: kiem tra day CAN_H/CAN_L, GND chung, tro 120R 2 dau, node con lai co chay khong");
    }
    if (alerts & TWAI_ALERT_ERR_ACTIVE) {
      Serial.println("[CAN] Back to ERROR-ACTIVE (bus OK)");
    }
  }
  static uint32_t lastSt = 0;
  if (now - lastSt >= 200) {
    lastSt = now;
    twai_status_info_t info;
    if (twai_get_status_info(&info) == ESP_OK) {
      canStateCode = (uint8_t)info.state;
      canTec = info.tx_error_counter;
      canRec = info.rx_error_counter;
      canMsgsToTx = info.msgs_to_tx;
      canRxMissed = info.rx_missed_count;
    }
  }
#else
  (void)now;
#endif
}

// =========================
// High-level CAN TX helpers
// =========================
void sendManualControlFrame() {
  uint8_t data[3];
  data[0] = control.vTargetPct;
  data[1] = (uint8_t)(int8_t)control.steer;
  data[2] = (uint8_t)control.direction;
  canSendFrame(CAN_ID_MANUAL_CONTROL, data, 3);
  if (!txQuiet) {
    Serial.printf("  -> MANUAL_CONTROL: V=%u%% Steer=%d Dir=%s\n",
                  control.vTargetPct, (int)control.steer, dirName(control.direction));
  }
}

void txAutoModeOnce(bool verbose) {
  uint8_t data[2];
  data[0] = (uint8_t)control.mode;
  data[1] = control.routeId;
  bool q = txQuiet;
  txQuiet = !verbose;
  canSendFrame(CAN_ID_AUTO_MODE_CMD, data, 2);
  txQuiet = q;
  if (verbose) {
    Serial.printf("  -> AUTO_MODE_CMD: Mode=%s(%u) Route=%u\n",
                  modeName(control.mode), (unsigned)data[0], (unsigned)control.routeId);
  }
}
void txCruiseOnce(bool verbose) {
  uint8_t data[2];
  data[0] = control.cruiseSpeedCmS;
  data[1] = control.cruiseEnable ? 1 : 0;
  bool q = txQuiet;
  txQuiet = !verbose;
  canSendFrame(CAN_ID_CRUISE_SET, data, 2);
  txQuiet = q;
  if (verbose) {
    Serial.printf("  -> CRUISE_SET: Speed=%u cm/s Enable=%u\n",
                  (unsigned)control.cruiseSpeedCmS, (unsigned)data[1]);
  }
}

// Ban tin event: gui ngay + gui lap them EVT_REPEAT_COUNT lan (idempotent)
void sendAutoModeFrame() {
  txAutoModeOnce(true);
  evt120Left = EVT_REPEAT_COUNT;
  evtLastMs = millis();
}
void sendCruiseSetFrame() {
  txCruiseOnce(true);
  evt130Left = EVT_REPEAT_COUNT;
  evtLastMs = millis();
}
void eventRepeatTick(uint32_t now) {
  if ((evt120Left == 0 && evt130Left == 0) || (now - evtLastMs) < EVT_REPEAT_GAP_MS) return;
  evtLastMs = now;
  if (evt120Left) { evt120Left--; txAutoModeOnce(false); }
  if (evt130Left) { evt130Left--; txCruiseOnce(false); }
}

void sendHeartbeatFrame() {
  uint8_t selfStatus = 0x00;
  if (WiFi.status() != WL_CONNECTED) selfStatus = 0x01;
  uint8_t data[1] = { selfStatus };
  canSendFrame(CAN_ID_HEARTBEAT_N1, data, 1);
  hb[0].status = selfStatus;
  hb[0].lastRxMs = millis();
  hb[0].seen = true;
  if (!txQuiet) Serial.printf("  -> HEARTBEAT_N1: Status=0x%02X\n", selfStatus);
}

// =========================
// Node status / diagnostics
// =========================
String nodeStatusString(int idx) {
  if (idx < 0 || idx >= 4) return "UNKNOWN";
  if (idx == 0) return (hb[0].status == 0x01) ? "ERROR" : "OK";
  if (!hb[idx].seen) return "NO_DATA";
  uint32_t age = millis() - hb[idx].lastRxMs;
  if (age > HEARTBEAT_TIMEOUT_MS) return "OFFLINE";
  if (hb[idx].status == 0x01) return "ERROR";
  return "OK";
}

bool isStale(bool has, uint32_t lastMs, uint32_t timeoutMs, uint32_t now) {
  return !has || (now - lastMs) > timeoutMs;
}
bool tofFresh(uint32_t now) { return !isStale(telem.hasTof, telem.tofMs, TOF_TIMEOUT_MS, now); }

bool sensorFaultNow(uint32_t now) {
  return nodeStatusString(2) != "OK" || !tofFresh(now) || telem.tofFrontCm == TOF_INVALID;
}
bool dangerFrontNow(uint32_t now) { return tofFresh(now) && telem.tofFrontCm != TOF_INVALID && telem.tofFrontCm < DANGER_FRONT_CM; }
bool dangerLeftNow(uint32_t now)  { return tofFresh(now) && telem.tofLeftCm  != TOF_INVALID && telem.tofLeftCm  < DANGER_SIDE_CM; }
bool dangerRightNow(uint32_t now) { return tofFresh(now) && telem.tofRightCm != TOF_INVALID && telem.tofRightCm < DANGER_SIDE_CM; }

// Failsafe (tuy chon): cam bien loi -> cat lenh chay, ve MANUAL
void failsafeCheck(uint32_t now) {
  bool active = failsafeEnable && sensorFaultNow(now);
  if (active && !failsafeActive) Serial.println("[FAILSAFE] Sensor fault -> inhibit motion");
  if (!active && failsafeActive) Serial.println("[FAILSAFE] Cleared");
  failsafeActive = active;
  if (!active) return;

  bool moving = control.vTargetPct > 0 || control.direction != DIR_STOP || control.mode != MODE_MANUAL;
  if (moving) {
    control.vTargetPct = 0;
    control.steer = 0;
    control.direction = DIR_STOP;
    if (control.mode != MODE_MANUAL) {
      control.mode = MODE_MANUAL;
      sendAutoModeFrame();
    }
    sendManualControlFrame();
  }
}

// Watchdog web: dang chay Manual ma khong con trang web nao poll -> dung xe
void webWatchdogCheck(uint32_t now) {
  if (!webWatchdogEnable) return;
  bool moving = control.mode == MODE_MANUAL && control.direction != DIR_STOP && control.vTargetPct > 0;
  if (moving && (now - lastWebMs) > WEB_WATCHDOG_MS) {
    control.vTargetPct = 0;
    control.steer = 0;
    control.direction = DIR_STOP;
    Serial.println("[WATCHDOG] Web link lost while moving -> STOP");
    sendManualControlFrame();
  }
}

// =========================
// VIRTUAL NODE SIMULATOR (Node 2/3/4)
// Chi so node = chi so hb[]: 1=Node2(Powertrain), 2=Node3(ADAS), 3=Node4(Cluster)
// node[i]=true: node do duoc MO PHONG (tat = dung node that tren bus CAN)
// txBus=true: khung mo phong con duoc PHAT LEN BUS CAN THAT (de S32K144 nhan duoc)
// =========================
struct SimState {
  bool enabled = false;
  bool txBus = false;
  bool node[4] = {false, false, true, true};   // N2 that (S32K144), N3/N4 chua co -> mo phong

  bool lost[4] = {false, false, false, false};
  bool err[4]  = {false, false, false, false};
  bool n3Stuck = false;
  bool n3Flaky = false;
  bool n3HbSlow = false;
  bool n3Noise = false;
  uint8_t flakyPct = 50;

  uint8_t tofF = 150, tofL = 80, tofR = 80;
  uint8_t stuckF = 150, stuckL = 80, stuckR = 80;
  float battV = 11.8f;
  uint8_t battPct = 85;
  float pitch = 0.0f;

  float speedF = 0.0f, distF = 0.0f;
  bool aebNow = false;
  uint8_t aebBurst = 0;

  uint32_t tN2 = 0, tN3 = 0, tN4p = 0, tN4b = 0;
  uint32_t hbT[4] = {0, 0, 0, 0};

  int caseId = 0;
  const char* caseName = "OFF";
};
SimState sim;

void simSetEnabled(bool on) {
  if (on && !sim.enabled) {
    sim.tN2 = sim.tN3 = sim.tN4p = sim.tN4b = 0;
    for (int i = 0; i < 4; i++) sim.hbT[i] = 0;
    sim.speedF = 0; sim.distF = 0;
    sim.aebBurst = 3;
  }
  sim.enabled = on;
  if (!on) { sim.caseId = 0; sim.caseName = "OFF"; }
  Serial.printf("[SIM] %s\n", on ? "ENABLED" : "DISABLED (node mo phong ngung phat -> telemetry se stale)");
}

void simDeliver(uint8_t node, uint32_t id, const uint8_t* d, uint8_t len) {
  if (!sim.node[node]) return;      // node that -> khong mo phong
  if (sim.lost[node]) return;
  if (node == 2 && sim.n3Flaky && (uint8_t)random(100) < sim.flakyPct) return;
  if (logRxFrames) canLogFrame("RX-SIM", id, d, len);
  canProcessRxFrame(id, d, len);
  if (sim.txBus) {                  // dua len bus that
    bool q = txQuiet;
    txQuiet = true;
    canSendFrame(id, d, len);
    txQuiet = q;
  }
}

void simHeartbeat(uint8_t node, uint32_t now) {
  uint32_t interval = (node == 2 && sim.n3HbSlow) ? 700 : 200;
  if (now - sim.hbT[node] < interval) return;
  sim.hbT[node] = now;
  uint8_t d[1] = { (uint8_t)(sim.err[node] ? 0x01 : 0x00) };
  simDeliver(node, CAN_ID_HEARTBEAT_N1 + node, d, 1);
}

void simTick(uint32_t now) {
  if (!sim.enabled) return;

  // ---- Node 2: odometry 0x200 @50ms (chi khi mo phong N2) ----
  if (now - sim.tN2 >= 50) {
    float dt = (now - sim.tN2) / 1000.0f;
    if (dt > 0.2f) dt = 0.05f;
    sim.tN2 = now;

    float target = 0;
    if (control.mode == MODE_MANUAL) {
      target = (control.direction == DIR_STOP) ? 0 : control.vTargetPct * 0.6f;
    } else if (control.mode == MODE_CRUISE) {
      target = control.cruiseEnable ? control.cruiseSpeedCmS : 0;
    } else {
      target = 30;
    }
    if (sim.aebNow && !sim.lost[2]) target = 0;

    sim.speedF += (target - sim.speedF) * 0.15f;
    sim.distF += sim.speedF * dt;
    uint16_t sp = sim.err[1] ? 0 : (uint16_t)(sim.speedF + 0.5f);
    uint16_t ds = (uint16_t)((uint32_t)sim.distF & 0xFFFF);
    uint8_t d[4] = { (uint8_t)(sp & 0xFF), (uint8_t)(sp >> 8), (uint8_t)(ds & 0xFF), (uint8_t)(ds >> 8) };
    simDeliver(1, CAN_ID_ODOMETRY_SPEED, d, 4);
  }

  // ---- Node 3: ToF 0x250 @100ms + AEB 0x050 (event: khi doi trang thai + lap khi dang phanh) ----
  if (now - sim.tN3 >= 100) {
    sim.tN3 = now;
    uint8_t f, l, r;
    if (sim.err[2]) {
      f = l = r = TOF_INVALID;
    } else if (sim.n3Stuck) {
      f = sim.stuckF; l = sim.stuckL; r = sim.stuckR;
    } else {
      f = sim.tofF; l = sim.tofL; r = sim.tofR;
      if (sim.n3Noise) {
        if (random(100) < 25) { f = (uint8_t)random(0, 256); }
        else { f = (uint8_t)clampInt((int)f + (int)random(-4, 5), 0, 254); }
        l = (uint8_t)clampInt((int)l + (int)random(-4, 5), 0, 254);
        r = (uint8_t)clampInt((int)r + (int)random(-4, 5), 0, 254);
      }
    }

    // AEB co tre (hysteresis): < 15cm phanh, > 30cm nha, o giua giu nguyen
    bool newAeb = sim.aebNow;
    if (f == TOF_INVALID) newAeb = false;
    else if (f < DANGER_FRONT_CM) newAeb = true;
    else if (f > AEB_RELEASE_CM) newAeb = false;
    if (newAeb != sim.aebNow) { sim.aebNow = newAeb; sim.aebBurst = 3; }

    uint8_t dt[3] = { f, l, r };
    simDeliver(2, CAN_ID_DISTANCE_OBST, dt, 3);

    if (sim.aebNow || sim.aebBurst > 0) {
      uint8_t da[2] = { (uint8_t)(sim.aebNow ? 0x01 : 0x00), f };
      simDeliver(2, CAN_ID_AEB_TRIGGER, da, 2);
      if (!sim.aebNow && sim.aebBurst > 0) sim.aebBurst--;
    }
  }

  // ---- Node 4: pitch 0x300 @50ms, battery 0x350 @500ms ----
  if (now - sim.tN4p >= 50) {
    sim.tN4p = now;
    int16_t raw = (int16_t)lroundf(sim.pitch * 10.0f);
    uint8_t d[2] = { (uint8_t)(raw & 0xFF), (uint8_t)(((uint16_t)raw) >> 8) };
    simDeliver(3, CAN_ID_INCLINE_DATA, d, 2);
  }
  if (now - sim.tN4b >= 500) {
    sim.tN4b = now;
    uint8_t d[2] = { (uint8_t)lroundf(sim.battV * 10.0f), sim.battPct };
    simDeliver(3, CAN_ID_BATTERY_STATUS, d, 2);
  }

  // ---- Heartbeats 0x701..0x703 ----
  simHeartbeat(1, now);
  simHeartbeat(2, now);
  simHeartbeat(3, now);
}

void simSendCrash(bool crash) {
  if (!sim.node[3]) { Serial.println("[SIM] Node 4 dang o che do THAT -> bo qua su kien crash mo phong"); return; }
  uint8_t d[2] = { (uint8_t)(crash ? 0xAA : 0x00), (uint8_t)(int8_t)(crash ? -25 : 0) };
  simDeliver(3, CAN_ID_CRASH_EVENT, d, 2);
  Serial.printf("[SIM] Crash event %s\n", crash ? "SENT (0xAA, -25)" : "CLEARED");
}

void simResetFaults() {
  for (int i = 0; i < 4; i++) { sim.lost[i] = false; sim.err[i] = false; }
  sim.n3Stuck = sim.n3Flaky = sim.n3HbSlow = sim.n3Noise = false;
  sim.flakyPct = 50;
  sim.tofF = 150; sim.tofL = 80; sim.tofR = 80;
  sim.stuckF = 150; sim.stuckL = 80; sim.stuckR = 80;
  sim.battV = 11.8f; sim.battPct = 85;
  sim.pitch = 0.0f;
}

bool simApplyCase(int id) {
  if (id < 1 || id > 16) return false;
  simResetFaults();
  simSetEnabled(true);
  sim.caseId = id;
  switch (id) {
    case 1:  sim.caseName = "CASE1 Normal"; break;
    case 2:  sim.tofF = 10; sim.caseName = "CASE2 Danger zone (front 10cm < 15cm, AEB)"; break;
    case 3:  sim.err[2] = true; sim.caseName = "CASE3 Sensor signal lost (N3 alive, HB=0x01, ToF=255)"; break;
    case 4:  sim.lost[2] = true; sim.caseName = "CASE4 Node3 CAN lost (no 0x250/0x050/0x702)"; break;
    case 5:  sim.n3Stuck = true; sim.caseName = "CASE5 Sensor stuck (frozen ToF)"; break;
    case 6:  sim.n3Flaky = true; sim.flakyPct = 50; sim.caseName = "CASE6 Node3 CAN flaky 50%"; break;
    case 7:  sim.n3HbSlow = true; sim.caseName = "CASE7 Node3 heartbeat slow 700ms"; break;
    case 8:  sim.n3Noise = true; sim.caseName = "CASE8 ToF noise/spikes"; break;
    case 9:  sim.tofL = 10; sim.caseName = "CASE9 Obstacle on LEFT (10cm)"; break;
    case 10: sim.lost[1] = true; sim.caseName = "CASE10 Node2 CAN lost (needs Node2 SIM on)"; break;
    case 11: sim.err[1] = true; sim.caseName = "CASE11 Node2 encoder error (needs Node2 SIM on)"; break;
    case 12: sim.lost[3] = true; sim.caseName = "CASE12 Node4 CAN lost"; break;
    case 13: sim.battV = 9.9f; sim.battPct = 8; sim.caseName = "CASE13 Low battery 9.9V/8%"; break;
    case 14: sim.pitch = 25.0f; sim.caseName = "CASE14 Steep slope +25deg"; break;
    case 15: sim.caseName = "CASE15 Crash event (0x020)"; break;
    case 16: sim.lost[1] = sim.lost[2] = sim.lost[3] = true; sim.caseName = "CASE16 Bus-off: N2+N3+N4 lost (N2 needs SIM on)"; break;
  }
  if (id == 15) simSendCrash(true); else simSendCrash(false);
  Serial.printf("[SIM] Apply %s\n", sim.caseName);
  return true;
}

// =========================
// AUTO MAP ROUTES (luoi 10x10, 1 o = 10cm)
// Luu trong NVS (Preferences) -> con sau khi khoi dong lai.
// Luu y: cac ham ben duoi KHONG dung struct trong tham so (tranh loi tu sinh prototype cua Arduino IDE).
// =========================
#include <Preferences.h>

static const uint8_t ROUTE_MAX_CELLS = 100;
static const uint8_t ROUTE_COUNT = 2;
// Frame route (MO RONG, chua co trong ma tran goc) DLC8:
// B0=route(1..2), B1=tong so buoc, B2=chi so buoc dau cua frame, B3..B7 = 5 lenh (0=Thang,1=Trai,2=Phai,0xFF=het)

struct RouteData {
  uint8_t len;      // so o (0 = chua co route)
  uint8_t heading;  // 0=Len,1=Phai,2=Xuong,3=Trai, 4=theo buoc dau tien
  uint8_t cells[ROUTE_MAX_CELLS]; // chi so o = hang*10 + cot
};
RouteData routes[ROUTE_COUNT];
Preferences prefs;

// Huong di tu o a sang o b: 0=len,1=phai,2=xuong,3=trai, -1 = khong ke nhau
int routeDir(uint8_t a, uint8_t b) {
  int ra = a / 10, ca = a % 10, rb = b / 10, cb = b % 10;
  if (rb == ra - 1 && cb == ca) return 0;
  if (rb == ra && cb == ca + 1) return 1;
  if (rb == ra + 1 && cb == ca) return 2;
  if (rb == ra && cb == ca - 1) return 3;
  return -1;
}

// Tra ve nullptr neu hop le, nguoc lai la thong bao loi
const char* routeValidate(const uint8_t* cells, uint8_t len, uint8_t heading) {
  if (len > ROUTE_MAX_CELLS) return "Quá 100 ô";
  if (heading > 4) return "Hướng ban đầu không hợp lệ";
  if (len == 0) return nullptr;
  if (len == 1) return "Cần ít nhất 2 ô (xuất phát và kết thúc)";
  bool seen[ROUTE_MAX_CELLS] = {false};
  for (uint8_t i = 0; i < len; i++) {
    if (cells[i] >= ROUTE_MAX_CELLS) return "Ô nằm ngoài lưới";
    if (seen[cells[i]]) return "Có ô bị lặp lại";
    seen[cells[i]] = true;
    if (i > 0 && routeDir(cells[i - 1], cells[i]) < 0) return "Hai ô liên tiếp phải kề nhau (trên/dưới/trái/phải)";
  }
  if (heading <= 3 && routeDir(cells[0], cells[1]) == (int)((heading + 2) % 4))
    return "Bước đầu đi ngược hướng xe ban đầu (quay đầu 180°)";
  return nullptr;
}

// Sinh chuoi lenh F/L/R tu duong di. Tra ve so buoc. out can >= ROUTE_MAX_CELLS+1 byte.
int routeBuildCmds(const uint8_t* cells, uint8_t len, uint8_t heading, char* out) {
  int n = 0;
  int prev = -1;
  for (uint8_t i = 1; i < len; i++) {
    int d = routeDir(cells[i - 1], cells[i]);
    int h = (i == 1) ? (heading <= 3 ? (int)heading : d) : prev;
    int rel = (d - h + 4) % 4;
    out[n++] = (rel == 0) ? 'F' : ((rel == 1) ? 'R' : ((rel == 3) ? 'L' : 'U'));
    prev = d;
  }
  out[n] = 0;
  return n;
}

void routesSave(int idx) {
  char key[4];
  snprintf(key, sizeof(key), "r%d", idx + 1);
  prefs.begin("routes", false);
  prefs.putBytes(key, &routes[idx], sizeof(RouteData));
  prefs.end();
}

void routesLoad() {
  prefs.begin("routes", false);
  for (int i = 0; i < ROUTE_COUNT; i++) {
    char key[4];
    snprintf(key, sizeof(key), "r%d", i + 1);
    RouteData tmp;
    memset(&tmp, 0, sizeof(tmp));
    size_t got = prefs.getBytes(key, &tmp, sizeof(tmp));
    if (got == sizeof(tmp) && routeValidate(tmp.cells, tmp.len, tmp.heading) == nullptr) {
      routes[i] = tmp;
    } else {
      memset(&routes[i], 0, sizeof(RouteData));
      routes[i].heading = 4;
    }
    Serial.printf("[ROUTE] Route %d loaded: %u cells\n", i + 1, (unsigned)routes[i].len);
  }
  prefs.end();
}

// Gui route qua CAN. Tra ve so frame da gui.
int routeSendCan(int idx) {
  char cmds[ROUTE_MAX_CELLS + 1];
  int n = routeBuildCmds(routes[idx].cells, routes[idx].len, routes[idx].heading, cmds);
  if (n <= 0) return 0;
  int frames = 0;
  for (int start = 0; start < n; start += 5) {
    uint8_t d[8];
    d[0] = (uint8_t)(idx + 1);
    d[1] = (uint8_t)n;
    d[2] = (uint8_t)start;
    for (int k = 0; k < 5; k++) {
      int p = start + k;
      uint8_t code = 0xFF;
      if (p < n) code = (cmds[p] == 'L') ? 1 : ((cmds[p] == 'R') ? 2 : 0);
      d[3 + k] = code;
    }
    canSendFrame(CAN_ID_ROUTE_DATA, d, 8);
    frames++;
  }
  Serial.printf("[ROUTE] Sent route %d: %d steps in %d frames (ID 0x%03lX) cmds=%s\n",
                idx + 1, n, frames, (unsigned long)CAN_ID_ROUTE_DATA, cmds);
  return frames;
}

void routeErr(const char* msg) {
  String j = "{\"ok\":false,\"err\":\"";
  j += msg;
  j += "\"}";
  server.send(400, "application/json; charset=utf-8", j);
}

int routeArgId() {
  int id = server.hasArg("id") ? server.arg("id").toInt() : 0;
  return (id >= 1 && id <= ROUTE_COUNT) ? id : 0;
}

void handleApiRouteGet() {
  int id = routeArgId();
  if (!id) { routeErr("Route ID không hợp lệ"); return; }
  const RouteData& r = routes[id - 1];
  char cmds[ROUTE_MAX_CELLS + 1];
  routeBuildCmds(r.cells, r.len, r.heading, cmds);

  String j = "{\"ok\":true,\"id\":";
  j += String(id);
  j += ",\"len\":"; j += String((int)r.len);
  j += ",\"heading\":"; j += String((int)r.heading);
  j += ",\"cells\":[";
  for (int i = 0; i < r.len; i++) {
    if (i) j += ",";
    j += String((int)r.cells[i]);
  }
  j += "],\"cmds\":\"";
  j += cmds;
  j += "\"}";
  server.send(200, "application/json; charset=utf-8", j);
}

void handleApiRouteSave() {
  int id = routeArgId();
  if (!id) { routeErr("Route ID không hợp lệ"); return; }

  RouteData tmp;
  memset(&tmp, 0, sizeof(tmp));
  tmp.heading = (uint8_t)clampInt(server.hasArg("heading") ? server.arg("heading").toInt() : 4, 0, 4);

  String cs = server.hasArg("cells") ? server.arg("cells") : "";
  int num = -1;
  for (unsigned int i = 0; i <= cs.length(); i++) {
    char ch = (i < cs.length()) ? cs[i] : ',';
    if (ch >= '0' && ch <= '9') {
      if (num < 0) num = 0;
      num = num * 10 + (ch - '0');
      if (num > 999) { routeErr("Chỉ số ô không hợp lệ"); return; }
    } else if (ch == ',') {
      if (num >= 0) {
        if (tmp.len >= ROUTE_MAX_CELLS) { routeErr("Quá 100 ô"); return; }
        if (num >= ROUTE_MAX_CELLS) { routeErr("Ô nằm ngoài lưới"); return; }
        tmp.cells[tmp.len++] = (uint8_t)num;
        num = -1;
      }
    }
  }

  const char* err = routeValidate(tmp.cells, tmp.len, tmp.heading);
  if (err) { routeErr(err); return; }

  routes[id - 1] = tmp;
  routesSave(id - 1);

  char cmds[ROUTE_MAX_CELLS + 1];
  int steps = routeBuildCmds(tmp.cells, tmp.len, tmp.heading, cmds);
  Serial.printf("[ROUTE] Saved route %d: %u cells, %d steps, cmds=%s\n", id, (unsigned)tmp.len, steps, cmds);
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiRouteSend() {
  int id = routeArgId();
  if (!id) { routeErr("Route ID không hợp lệ"); return; }
  int frames = routeSendCan(id - 1);
  if (frames <= 0) { routeErr("Route trống, chưa có gì để gửi"); return; }
  String j = "{\"ok\":true,\"frames\":";
  j += String(frames);
  j += "}";
  server.send(200, "application/json", j);
}

void routesRegisterWeb() {
  server.on("/api/route", HTTP_GET, handleApiRouteGet);
  server.on("/api/route/save", HTTP_POST, handleApiRouteSave);
  server.on("/api/route/send", HTTP_POST, handleApiRouteSend);
}

// =========================
// Web UI (embedded)
// =========================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>ESP32-S3 CAN Gateway Dashboard</title>
  <style>
    :root { --bg:#0b1220; --card:#121a2b; --muted:#8aa0c2; --text:#e7eefc; --line:#22314d; --cyan:#22d3ee; --blue:#3b82f6; --rose:#fb7185; --amber:#fbbf24; --green:#34d399; }
    * { box-sizing: border-box; }
    body { margin:0; font-family: system-ui, -apple-system, Segoe UI, Roboto, Arial, sans-serif; background: var(--bg); color: var(--text); }
    .wrap { max-width: 1200px; margin: 0 auto; padding: 16px; }
    h1 { margin: 0 0 4px; font-size: 20px; }
    h2 { margin: 0 0 10px; font-size: 15px; color: #d7e5ff; }
    h3 { margin: 12px 0 6px; font-size: 13px; color: #b9cdee; }
    .sub { color: var(--muted); font-size: 12px; }
    .grid { display: grid; gap: 12px; }
    .g2 { grid-template-columns: repeat(2, minmax(0,1fr)); }
    .g3 { grid-template-columns: repeat(3, minmax(0,1fr)); }
    .g4 { grid-template-columns: repeat(4, minmax(0,1fr)); }
    @media (max-width: 900px){ .g2,.g3,.g4{ grid-template-columns: 1fr; } }
    .card { background: var(--card); border: 1px solid var(--line); border-radius: 12px; padding: 14px; }
    .card.test { border-color:#7c5a10; }
    .row { display:flex; gap:10px; align-items:center; flex-wrap: wrap; }
    .space { justify-content: space-between; }
    .pill { display:inline-block; padding: 3px 8px; border-radius: 999px; font-size: 11px; border:1px solid var(--line); color: var(--muted); }
    .ok { color: #052; background:#a7f3d0; border-color:#6ee7b7; }
    .bad { color: #300; background:#fecaca; border-color:#fca5a5; }
    .warn { color: #3a2500; background:#fde68a; border-color:#fcd34d; }
    .btn { background:#1e293b; color:#eaf2ff; border:1px solid #334155; border-radius:8px; padding:8px 12px; cursor:pointer; font-weight:600; }
    .btn:hover { background:#243449; }
    .btn.primary { background:#0ea5e9; border-color:#0284c7; color:#001018; }
    .btn.danger { background:#ef4444; border-color:#dc2626; color:#fff; }
    .btn.success { background:#10b981; border-color:#059669; color:#00140d; }
    .btn.mode.active { outline: 2px solid var(--cyan); background:#0b3b4a; }
    .btn.case { font-size:12px; padding:8px; text-align:left; }
    .btn.case.active { outline: 2px solid var(--amber); background:#3a2e0a; }
    label { font-size: 12px; color: var(--muted); display:block; margin-bottom: 4px; }
    label.sw { display:flex; align-items:center; gap:8px; font-size:13px; color:var(--text); margin:0; cursor:pointer; background:#0d1524; border:1px solid var(--line); border-radius:8px; padding:7px 9px; }
    label.sw input { width:16px; height:16px; }
    input[type=range] { width: 100%; }
    input[type=number], select { width:100%; background:#0e1626; color:var(--text); border:1px solid var(--line); border-radius:8px; padding:8px; }
    .metric { background:#0d1524; border:1px solid var(--line); border-radius:10px; padding:10px; }
    .metric.stale { opacity:.55; border-color:#fcd34d; }
    .metric .k { color: var(--muted); font-size: 11px; }
    .metric .v { font-size: 20px; font-weight: 700; margin-top: 2px; }
    .metric .u { color: var(--muted); font-size: 12px; margin-left: 4px; font-weight: 500; }
    .bar { height: 10px; background:#0a1020; border:1px solid var(--line); border-radius:999px; overflow:hidden; }
    .bar > i { display:block; height:100%; background: linear-gradient(90deg,#22c55e,#84cc16); width:0%; }
    .kv { display:flex; justify-content:space-between; gap:8px; font-size:12px; padding:4px 0; border-bottom:1px dashed #20304a; }
    .kv:last-child { border-bottom:0; }
    .muted { color: var(--muted); }
    .mono { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; }
    .warnText { color: #fcd34d; }
    .dangerText { color: #fca5a5; }
    .okText { color: #86efac; }
    .footer { margin-top: 10px; color: var(--muted); font-size: 12px; }

    /* ---- tabs ---- */
    .tabs { display:flex; gap:8px; margin-bottom:12px; }
    .tab { background:#0d1524; color:var(--muted); border:1px solid var(--line); border-radius:8px 8px 0 0; padding:9px 16px; cursor:pointer; font-weight:700; }
    .tab.active { background:var(--card); color:var(--text); border-color:#2b6a9e; border-bottom-color:var(--card); }

    /* ---- auto map grid ---- */
    .gmap { grid-template-columns: minmax(0,1.2fr) minmax(0,1fr); }
    @media (max-width: 900px){ .gmap{ grid-template-columns: 1fr; } }
    #mapGrid { display:grid; grid-template-columns: repeat(10, 1fr); gap:4px; max-width:560px; }
    .cell { aspect-ratio:1; background:#0d1524; border:1px solid var(--line); border-radius:6px; color:var(--muted); cursor:pointer; display:flex; flex-direction:column; align-items:center; justify-content:center; font-size:11px; position:relative; user-select:none; }
    .cell:hover { border-color:var(--cyan); }
    .cell.on { background:#12304a; border-color:#2b6a9e; color:#dbeafe; }
    .cell.start { background:#0f5132; border-color:#34d399; color:#d1fae5; }
    .cell.end { background:#5b1a1a; border-color:#fb7185; color:#ffe4e6; }
    .cell b { font-size:13px; }
    .cell .ar { font-size:15px; line-height:1; }
    .cell .tn { position:absolute; top:2px; right:4px; font-style:normal; font-size:10px; font-weight:700; color:#fbbf24; }
  </style>
</head>
<body>
  <div class="wrap">
    <div class="row space" style="margin-bottom:12px;">
      <div>
        <h1>ESP32-S3 CAN Gateway Dashboard (Node 1)</h1>
        <div class="sub">Wi-Fi STA • CAN thật 500 kbps (TWAI) • Node 2 = S32K144 thật • Node 3/4 mô phỏng được</div>
      </div>
      <div class="row">
        <span id="canPill" class="pill">CAN: --</span>
        <span id="wifiPill" class="pill">WiFi: --</span>
        <span id="ipPill" class="pill mono">IP: --</span>
        <span id="modePill" class="pill">Mode: --</span>
      </div>
    </div>

    <div class="tabs">
      <button class="tab active" id="tabBtnMain" onclick="showTab('main')">Điều khiển &amp; Test</button>
      <button class="tab" id="tabBtnMap" onclick="showTab('map')">Auto Map</button>
    </div>

    <div id="tabMain">

    <!-- ================= TEST PANEL ================= -->
    <div class="card test" style="margin-bottom:12px;">
      <div class="row space">
        <h2 style="margin:0;">🧪 TEST / Fault Injection — mô phỏng Node 2, 3 (cảm biến), 4</h2>
        <span id="casePill" class="pill">Case: --</span>
      </div>

      <div class="row" style="margin:10px 0;">
        <label class="sw"><input type="checkbox" id="swEnabled" onchange="simSet('enabled', this.checked?1:0)"> SIM bật</label>
        <label class="sw" title="ESP32-S3 sẽ phát khung của node mô phỏng lên bus CAN thật (S32K144 nhận được)"><input type="checkbox" id="swTxBus" onchange="simSet('txbus', this.checked?1:0)"> Phát khung giả lên bus CAN thật</label>
        <label class="sw"><input type="checkbox" id="swLog" onchange="simSet('logrx', this.checked?1:0)"> Log RX ra Serial</label>
        <label class="sw"><input type="checkbox" id="swLogTx" onchange="simSet('logtx', this.checked?1:0)"> Log TX định kỳ (0x100/0x700)</label>
        <label class="sw"><input type="checkbox" id="swFs" onchange="simSet('failsafe', this.checked?1:0)"> Failsafe: cảm biến lỗi → cắt lệnh chạy</label>
        <label class="sw"><input type="checkbox" id="swWd" onchange="simSet('webwd', this.checked?1:0)"> Watchdog web: mất kết nối → dừng xe</label>
      </div>
      <div class="row" style="margin-bottom:10px;">
        <span class="sub">Nguồn dữ liệu (bật = mô phỏng, tắt = node thật trên bus):</span>
        <label class="sw"><input type="checkbox" id="swN2" onchange="simSet('nsim2', this.checked?1:0)"> Node 2</label>
        <label class="sw"><input type="checkbox" id="swN3" onchange="simSet('nsim3', this.checked?1:0)"> Node 3 (ADAS)</label>
        <label class="sw"><input type="checkbox" id="swN4" onchange="simSet('nsim4', this.checked?1:0)"> Node 4 (Cluster)</label>
        <button class="btn" onclick="simCase(1)">↺ Reset về Normal</button>
        <button class="btn danger" onclick="simSet('enabled',0)">⏹ Tắt SIM</button>
      </div>

      <div class="row" id="diagRow" style="margin-bottom:6px;">
        <span id="dSensor" class="pill">Sensor: --</span>
        <span id="dFront" class="pill">Front: --</span>
        <span id="dLeft" class="pill">Left: --</span>
        <span id="dRight" class="pill">Right: --</span>
        <span id="dFs" class="pill">Failsafe: --</span>
      </div>

      <h3>Kịch bản có sẵn (1 nút = 1 case)</h3>
      <div class="grid g4" id="caseBtns"></div>

      <h3>Công tắc lỗi riêng lẻ (có thể kết hợp nhiều lỗi cùng lúc)</h3>
      <div class="grid g4" id="faultBox"></div>

      <h3>Giá trị mô phỏng</h3>
      <div class="grid g3" id="sliderBox"></div>

      <h3>Sự kiện</h3>
      <div class="row">
        <button class="btn danger" onclick="simEvent('crash')">💥 Gửi Crash (0x020)</button>
        <button class="btn" onclick="simEvent('crash_clear')">Xóa Crash</button>
      </div>
      <div class="sub" style="margin-top:8px;">
        AEB theo tài liệu: cản &lt; 15cm → phanh (0x050=0x01), nhả khi cản &gt; 30cm. Case 5 (stuck): ToF đứng giá trị cũ → kéo Front xuống &lt; 15 vẫn không có AEB.<br>
        Hiện chỉ có Node 1 + S32K144 thật: để S32K144 không bị failsafe vì mất Node 3, hãy bật SIM + "Phát khung giả lên bus CAN thật" với Node 3 (và Node 4) mô phỏng, Node 2 để tắt (dùng thật).
        Case 10, 11, 16 chỉ có tác dụng khi bật mô phỏng Node 2 (lúc chưa nối S32K144).
      </div>
    </div>

    <div class="grid g2">
      <div class="card">
        <h2>1) Chế độ lái (AUTO_MODE_CMD 0x120)</h2>
        <div class="row" style="margin-bottom:10px;">
          <button class="btn mode" id="btnMode0" onclick="setMode(0,true)">Manual</button>
          <button class="btn mode" id="btnMode1" onclick="setMode(1,true)">Cruise</button>
          <button class="btn mode" id="btnMode2" onclick="setMode(2,true)">Auto Map</button>
        </div>
        <div class="grid g2">
          <div>
            <label for="routeSel">Route ID (Auto Map)</label>
            <select id="routeSel" onchange="modeDirty=true">
              <option value="1">Route 1</option>
              <option value="2">Route 2</option>
            </select>
          </div>
          <div style="display:flex; align-items:flex-end;">
            <button class="btn primary" style="width:100%;" onclick="applyMode()">Gửi 0x120 (Mode + Route)</button>
          </div>
        </div>
        <div class="sub" style="margin-top:8px;">Mode: 0=Manual, 1=Cruise, 2=Auto Map. Bản tin event, gửi 1 lần + lặp lại 2 lần (cách 50ms) để chắc chắn tới Node 2.</div>
      </div>

      <div class="card">
        <h2>2) Cruise Control (CRUISE_SET 0x130)</h2>
        <div class="row" style="margin-bottom:8px;">
          <button class="btn" onclick="setCruisePreset(20)">20 cm/s</button>
          <button class="btn" onclick="setCruisePreset(30)">30 cm/s</button>
          <button class="btn" onclick="setCruisePreset(40)">40 cm/s</button>
        </div>
        <div class="grid g2">
          <div>
            <label for="cruiseSpeed">Tốc độ Cruise (cm/s)</label>
            <input id="cruiseSpeed" type="number" min="0" max="255" value="30" oninput="cruiseDirty=true">
          </div>
          <div>
            <label for="cruiseEnable">Enable</label>
            <select id="cruiseEnable" onchange="cruiseDirty=true">
              <option value="1">1 - Bật</option>
              <option value="0">0 - Tắt</option>
            </select>
          </div>
        </div>
        <div class="row" style="margin-top:10px;">
          <button class="btn success" onclick="applyCruise(1)">Gửi 0x130 (Set + Enable)</button>
          <button class="btn" onclick="applyCruise(0)">Gửi 0x130 (Disable)</button>
        </div>
        <div class="sub" style="margin-top:8px;">Bản tin 0x130 gửi theo event (có lặp lại).</div>
      </div>
    </div>

    <div class="grid g2" style="margin-top:12px;">
      <div class="card">
        <h2>3) Manual Control (MANUAL_CONTROL 0x100, chu kỳ 50ms)</h2>
        <div class="sub" style="margin-bottom:8px; color:#fcd34d;">⚠ Đang nối CAN thật: slider sẽ điều khiển động cơ thật. Kê bánh xe lên khi thử.</div>
        <div style="margin-bottom:10px;">
          <label for="vTarget">V_target (%) <span id="vTargetVal" class="mono"></span></label>
          <input id="vTarget" type="range" min="0" max="100" value="0" oninput="onManualChanged()">
        </div>
        <div style="margin-bottom:10px;">
          <label for="steer">Steer (-100..+100) <span id="steerVal" class="mono"></span></label>
          <input id="steer" type="range" min="-100" max="100" value="0" oninput="onManualChanged()">
          <div class="row" style="margin-top:6px;">
            <button class="btn" onclick="centerSteer()">Steer = 0</button>
          </div>
        </div>
        <div style="margin-bottom:10px;">
          <label>Direction</label>
          <div class="row">
            <button class="btn" id="dir0" onclick="setDirection(0)">Stop (0)</button>
            <button class="btn" id="dir1" onclick="setDirection(1)">Forward (1)</button>
            <button class="btn" id="dir2" onclick="setDirection(2)">Reverse (2)</button>
          </div>
        </div>
        <div class="row">
          <button class="btn primary" onclick="sendManualNow()">Cập nhật lệnh tay</button>
          <button class="btn danger" onclick="emergencyStop()">STOP khẩn</button>
        </div>
        <div class="sub" style="margin-top:8px;">0x100 phát liên tục mỗi 50ms khi ở chế độ Manual (keep-alive cho Node 2), kể cả khi V=0.</div>
      </div>

      <div class="card">
        <h2>4) Dashboard Telemetry (0x200,0x250,0x300,0x350,0x050,0x020)</h2>
        <div class="grid g3">
          <div class="metric" id="mSpeed"><div class="k">Tốc độ (0x200)</div><div class="v"><span id="speed">--</span><span class="u">cm/s</span></div></div>
          <div class="metric" id="mDist"><div class="k">Quãng đường (0x200)</div><div class="v"><span id="dist">--</span><span class="u">cm</span></div></div>
          <div class="metric" id="mPitch"><div class="k">Góc dốc Pitch (0x300)</div><div class="v"><span id="pitch">--</span><span class="u">deg</span></div></div>
        </div>
        <div class="grid g2" style="margin-top:10px;">
          <div class="metric" id="mBatt">
            <div class="k">Pin (0x350)</div>
            <div class="v"><span id="battV">--</span><span class="u">V</span> <span class="muted" style="font-size:14px;">/</span> <span id="battPct">--</span><span class="u">%</span></div>
            <div class="bar" style="margin-top:8px;"><i id="battBar"></i></div>
          </div>
          <div class="metric" id="mTof">
            <div class="k">Vật cản ToF (0x250)</div>
            <div class="kv"><span>Front</span><span class="mono" id="tofF">-- cm</span></div>
            <div class="kv"><span>Left</span><span class="mono" id="tofL">-- cm</span></div>
            <div class="kv"><span>Right</span><span class="mono" id="tofR">-- cm</span></div>
          </div>
        </div>
        <div class="grid g2" style="margin-top:10px;">
          <div class="metric" id="mAeb">
            <div class="k">AEB (0x050)</div>
            <div class="v" id="aebState">--</div>
            <div class="sub">Khoảng cách cản: <span id="aebDist" class="mono">--</span> cm</div>
          </div>
          <div class="metric" id="mCrash">
            <div class="k">Crash (0x020)</div>
            <div class="v" id="crashState">--</div>
            <div class="sub">Gia tốc đỉnh (raw B1): <span id="crashAcc" class="mono">--</span></div>
          </div>
        </div>
        <div class="sub" style="margin-top:8px;">Ô mờ viền vàng = dữ liệu cũ (stale). ToF 255 = không hợp lệ. Chưa có encoder: tốc độ thật từ Node 2 có thể = 0.</div>
      </div>
    </div>

    <div class="grid g2" style="margin-top:12px;">
      <div class="card">
        <h2>5) Trạng thái mạng & Heartbeat (0x700-0x703, timeout &gt; 600ms)</h2>
        <div class="grid g2">
          <div class="metric"><div class="k">Node 1 Gateway (0x700)</div><div class="v" id="n1">--</div><div class="sub mono" id="n1i">--</div></div>
          <div class="metric"><div class="k">Node 2 Powertrain (0x701)</div><div class="v" id="n2">--</div><div class="sub mono" id="n2i">--</div></div>
          <div class="metric"><div class="k">Node 3 ADAS (0x702)</div><div class="v" id="n3">--</div><div class="sub mono" id="n3i">--</div></div>
          <div class="metric"><div class="k">Node 4 Cluster (0x703)</div><div class="v" id="n4">--</div><div class="sub mono" id="n4i">--</div></div>
        </div>
        <div class="sub" style="margin-top:8px;">OK / ERROR (status=0x01) / OFFLINE (&gt;600ms) / NO_DATA (chưa từng nhận).</div>
      </div>

      <div class="card">
        <h2>6) Trạng thái lệnh hiện tại / CAN driver</h2>
        <div class="kv"><span>Mode</span><span class="mono" id="curMode">--</span></div>
        <div class="kv"><span>Route</span><span class="mono" id="curRoute">--</span></div>
        <div class="kv"><span>Manual V_target / Steer / Dir</span><span class="mono" id="curManual">--</span></div>
        <div class="kv"><span>Cruise Speed / Enable</span><span class="mono" id="curCruise">--</span></div>
        <div class="kv"><span>CAN TX (queue ok / fail)</span><span class="mono" id="canTx">--</span></div>
        <div class="kv"><span>CAN RX (frame nhận được)</span><span class="mono" id="canRx">--</span></div>
        <div class="kv"><span>CAN lỗi TEC / REC / bus-off</span><span class="mono" id="canErr">--</span></div>
        <div class="kv"><span>WiFi RSSI</span><span class="mono" id="rssi">--</span></div>
        <div class="kv"><span>Uptime</span><span class="mono" id="uptime">--</span></div>
        <div class="footer">
          - CAN 500 kbps, 11-bit, TX=GPIO5 RX=GPIO4 → SN65HVD230. Cần GND chung + trở 120Ω ở 2 đầu bus.<br>
          - Nếu CAN báo ERROR-PASSIVE / TX fail tăng: kiểm tra dây CAN_H/CAN_L, trở kết thúc, baudrate S32K144.
        </div>
      </div>
    </div>
    </div><!-- /tabMain -->

    <!-- ================= AUTO MAP TAB ================= -->
    <div id="tabMap" style="display:none">
      <div class="card">
        <div class="row space">
          <h2 style="margin:0;">🗺️ Auto Map — lưới 10×10, mỗi ô = 1 bước 10 cm</h2>
          <span id="rtState" class="pill">--</span>
        </div>
        <div class="sub" style="margin:6px 0 12px;">
          Bấm ô đầu tiên = ô xuất phát (S). Bấm tiếp các ô kề (trên/dưới/trái/phải) ô cuối để kéo dài đường đi; ô bấm sau cùng = ô kết thúc (E).
          Bấm lại vào ô cuối để xóa nó. Đi thẳng hay rẽ được tính từ vị trí tương đối giữa ô trước và ô sau.
        </div>
        <div class="grid gmap">
          <div>
            <div id="mapGrid"></div>
            <div class="sub" style="margin-top:6px;">Hàng 0 ở trên cùng, cột 0 ở bên trái. Mũi tên = hướng đi sang ô kế tiếp; chữ L/R màu vàng = xe rẽ trái/phải tại ô đó rồi đi tiếp 10 cm.</div>
          </div>
          <div>
            <div class="grid g2" style="margin-bottom:10px;">
              <div>
                <label for="rtSel">Route cần chỉnh</label>
                <select id="rtSel" onchange="onRouteSelChange()">
                  <option value="1">Route 1</option>
                  <option value="2">Route 2</option>
                </select>
              </div>
              <div>
                <label for="rtHeading">Hướng xe ban đầu</label>
                <select id="rtHeading" onchange="rtHeadingChanged()">
                  <option value="4">Tự động (theo bước đầu)</option>
                  <option value="0">Lên ↑</option>
                  <option value="1">Phải →</option>
                  <option value="2">Xuống ↓</option>
                  <option value="3">Trái ←</option>
                </select>
              </div>
            </div>
            <div class="row" style="margin-bottom:10px;">
              <button class="btn" onclick="rtUndo()">↶ Xóa ô cuối</button>
              <button class="btn danger" onclick="rtClear()">Xóa hết</button>
              <button class="btn" onclick="loadRoute()">⟳ Tải từ thiết bị</button>
            </div>
            <div class="row" style="margin-bottom:10px;">
              <button class="btn success" onclick="saveRoute()">💾 Lưu vào ESP32</button>
              <button class="btn primary" onclick="sendRoute()">📡 Gửi route qua CAN (0x140)</button>
            </div>
            <div class="metric" style="margin-bottom:10px;">
              <div class="k">Tổng quan</div>
              <div class="kv"><span>Số ô</span><span class="mono" id="rtCells">0</span></div>
              <div class="kv"><span>Số bước / quãng đường</span><span class="mono" id="rtSteps">0 bước / 0 cm</span></div>
              <div class="kv"><span>Thẳng / Trái / Phải</span><span class="mono" id="rtCount">0 / 0 / 0</span></div>
            </div>
            <div class="metric">
              <div class="k">Chuỗi lệnh (F = thẳng, L = rẽ trái, R = rẽ phải)</div>
              <div class="mono" id="rtCmds" style="word-break:break-all; margin-top:4px;">--</div>
            </div>
            <div class="sub" id="rtMsg" style="margin-top:10px;"></div>
            <div class="sub" style="margin-top:6px;">Lưu ý: 0x140 là bản tin mở rộng, chưa có trong ma trận CAN gốc — Node 2 cần xử lý thì mới dùng được.</div>
          </div>
        </div>
      </div>
    </div><!-- /tabMap -->
  </div>

<script>
let selectedMode = 0, selectedDir = 0;
let modeDirty = false, cruiseDirty = false;

const CASES = [
  [1,'1. Cảm biến bình thường','ToF front=150, không lỗi'],
  [2,'2. Danger zone (front 10cm)','Cản < 15cm → AEB kích hoạt'],
  [3,'3. Mất tín hiệu cảm biến','Node3 còn sống, HB=0x01, ToF=255'],
  [4,'4. Mất CAN cụm cảm biến','Node3 ngừng phát 0x250/0x050/0x702'],
  [5,'5. Cảm biến treo (stuck)','ToF đứng giá trị cũ, AEB không phản ứng'],
  [6,'6. CAN Node3 chập chờn 50%','Rơi ngẫu nhiên frame'],
  [7,'7. Heartbeat Node3 chậm 700ms','Nhấp nháy OK/OFFLINE'],
  [8,'8. ToF nhiễu / spike','Giá trị front nhảy loạn'],
  [9,'9. Vật cản bên TRÁI 10cm','Danger side'],
  [10,'10. Mất CAN Node 2','Cần bật mô phỏng Node 2'],
  [11,'11. Node 2 lỗi encoder','Cần bật mô phỏng Node 2'],
  [12,'12. Mất CAN Node 4','Không còn pitch/pin/0x703'],
  [13,'13. Pin yếu 9.9V / 8%',''],
  [14,'14. Dốc lớn +25°',''],
  [15,'15. Va chạm (Crash)','0x020 = 0xAA'],
  [16,'16. Bus-off (mất N2+N3+N4)','N2 cần bật mô phỏng']
];
const FAULTS = [
  ['n3lost','Node 3 mất CAN'], ['n3err','Cảm biến mất tín hiệu (N3 HB=0x01)'],
  ['stuck','Cảm biến treo (stuck)'], ['noise','ToF nhiễu/spike'],
  ['flaky','CAN N3 chập chờn'], ['hbslow','Heartbeat N3 chậm'],
  ['n2lost','Node 2 mất CAN'], ['n2err','Node 2 lỗi encoder'],
  ['n4lost','Node 4 mất CAN'], ['n4err','Node 4 lỗi (HB=0x01)']
];
// [key,label,min,max,step,default]
const SLIDERS = [
  ['tofF','ToF Front (cm, 255=N/A)',0,255,1,150],
  ['tofL','ToF Left (cm)',0,255,1,80],
  ['tofR','ToF Right (cm)',0,255,1,80],
  ['battV','Pin (V)',8,13,0.1,11.8],
  ['battPct','Pin (%)',0,100,1,85],
  ['pitch','Pitch (deg)',-40,40,0.5,0],
  ['flakyPct','Tỉ lệ rơi frame N3 (%)',0,100,5,50]
];

function byId(id){ return document.getElementById(id); }
function fmt(n, d=0){ if(n===null||n===undefined||Number.isNaN(n)) return '--'; return Number(n).toFixed(d); }

async function apiGet(path){
  const r = await fetch(path, {cache:'no-store'});
  if(!r.ok) throw new Error('HTTP '+r.status);
  return await r.json();
}
async function apiPost(path, params){
  const body = new URLSearchParams(params);
  const r = await fetch(path, {method:'POST', headers:{'Content-Type':'application/x-www-form-urlencoded'}, body});
  if(!r.ok) throw new Error('HTTP '+r.status);
  return await r.json();
}

function setMode(m, user){
  selectedMode = m;
  if(user) modeDirty = true;
  [0,1,2].forEach(i => byId('btnMode'+i).classList.toggle('active', i===m));
}
function setDirection(d){
  selectedDir = d;
  [0,1,2].forEach(i => byId('dir'+i).classList.toggle('active', i===d));
  onManualChanged(false);
}
function centerSteer(){ byId('steer').value = 0; onManualChanged(); }
function setCruisePreset(v){ byId('cruiseSpeed').value = v; cruiseDirty = true; }

function onManualChanged(send=true){
  byId('vTargetVal').textContent = '(' + byId('vTarget').value + '%)';
  byId('steerVal').textContent = '(' + byId('steer').value + ')';
  if(send) sendManualNow(false);
}

async function sendManualNow(showErr=true){
  try{
    await apiPost('/api/manual', { v: byId('vTarget').value, s: byId('steer').value, d: selectedDir });
  }catch(e){ if(showErr) console.warn(e); }
}
async function emergencyStop(){
  byId('vTarget').value = 0;
  setDirection(0);
  byId('vTargetVal').textContent = '(0%)';
  try{ await apiPost('/api/stop', {}); }catch(e){ console.warn(e); }
}
async function applyMode(){
  try{
    await apiPost('/api/mode', { mode: selectedMode, route: byId('routeSel').value });
    modeDirty = false;
    await refreshState();
  }catch(e){ alert('Lỗi gửi mode: '+e.message); }
}
async function applyCruise(forceEnable){
  const en = (forceEnable !== undefined) ? forceEnable : parseInt(byId('cruiseEnable').value,10);
  byId('cruiseEnable').value = String(en);
  try{
    await apiPost('/api/cruise', { speed: byId('cruiseSpeed').value, enable: en });
    cruiseDirty = false;
    await refreshState();
  }catch(e){ alert('Lỗi gửi cruise: '+e.message); }
}

// ---------- TEST panel ----------
function buildTestUI(){
  byId('caseBtns').innerHTML = CASES.map(c =>
    `<button class="btn case" id="case${c[0]}" title="${c[2]}" onclick="simCase(${c[0]})">${c[1]}</button>`).join('');
  byId('faultBox').innerHTML = FAULTS.map(f =>
    `<label class="sw"><input type="checkbox" id="f_${f[0]}" onchange="simSet('${f[0]}', this.checked?1:0)">${f[1]}</label>`).join('');
  byId('sliderBox').innerHTML = SLIDERS.map(s =>
    `<div><label for="sl_${s[0]}">${s[1]} <span id="slv_${s[0]}" class="mono"></span></label>` +
    `<input id="sl_${s[0]}" type="range" min="${s[2]}" max="${s[3]}" step="${s[4]}" value="${s[5]}" oninput="onSlider('${s[0]}')"></div>`).join('');
}
async function simCase(id){
  try{ await apiPost('/api/sim/case', {id:id}); await refreshState(); }catch(e){ alert('Lỗi: '+e.message); }
}
async function simSet(k, v){
  try{ await apiPost('/api/sim/set', {k:k, v:v}); await refreshState(); }catch(e){ console.warn(e); }
}
async function simEvent(name){
  try{ await apiPost('/api/sim/event', {name:name}); await refreshState(); }catch(e){ console.warn(e); }
}
const simTimers = {};
function onSlider(k){
  const el = byId('sl_'+k);
  byId('slv_'+k).textContent = '(' + el.value + ')';
  clearTimeout(simTimers[k]);
  simTimers[k] = setTimeout(async () => {
    try{ await apiPost('/api/sim/set', {k:k, v:el.value}); }catch(e){ console.warn(e); }
  }, 120);
}

function setPillState(el, text, cls){
  el.textContent = text;
  el.className = 'pill ' + (cls||'');
}
function setNodeBox(idBase, status, info){
  const v = byId(idBase);
  const i = byId(idBase+'i');
  v.textContent = status || '--';
  i.textContent = info || '';
  v.className = 'v ' + (status==='OK' ? 'okText' : (status==='OFFLINE'||status==='ERROR' ? 'dangerText' : (status==='NO_DATA' ? 'warnText' : '')));
}
function tofTxt(v){ return (v>=255) ? 'N/A (255)' : (v + ' cm'); }
function setStale(id, on){ byId(id).classList.toggle('stale', !!on); }

function renderSim(s){
  const sm = s.sim; if(!sm) return;
  byId('swEnabled').checked = !!sm.en;
  byId('swTxBus').checked = !!sm.txbus;
  byId('swLog').checked = !!sm.log;
  byId('swLogTx').checked = !!sm.logtx;
  byId('swFs').checked = !!sm.fs;
  byId('swWd').checked = !!sm.wd;
  byId('swN2').checked = !!sm.nsim2;
  byId('swN3').checked = !!sm.nsim3;
  byId('swN4').checked = !!sm.nsim4;
  setPillState(byId('casePill'), 'Case: ' + sm.case_name, sm.en ? 'warn' : '');
  CASES.forEach(c => byId('case'+c[0]).classList.toggle('active', sm.case_id===c[0]));
  FAULTS.forEach(f => { byId('f_'+f[0]).checked = !!sm[f[0]]; });
  SLIDERS.forEach(sl => {
    const el = byId('sl_'+sl[0]);
    if(document.activeElement !== el) el.value = sm[sl[0]];
    byId('slv_'+sl[0]).textContent = '(' + el.value + ')';
  });
  const d = s.diag || {};
  setPillState(byId('dSensor'), 'Sensor: ' + (d.sensor_fault ? 'FAULT' : 'OK'), d.sensor_fault ? 'bad' : 'ok');
  setPillState(byId('dFront'), 'Front: ' + (d.danger_front ? 'DANGER' : 'clear'), d.danger_front ? 'bad' : 'ok');
  setPillState(byId('dLeft'), 'Left: ' + (d.danger_left ? 'DANGER' : 'clear'), d.danger_left ? 'bad' : 'ok');
  setPillState(byId('dRight'), 'Right: ' + (d.danger_right ? 'DANGER' : 'clear'), d.danger_right ? 'bad' : 'ok');
  setPillState(byId('dFs'), 'Failsafe: ' + (d.failsafe ? 'ĐANG CẮT LỆNH' : (sm.fs ? 'armed' : 'off')), d.failsafe ? 'bad' : (sm.fs ? 'warn' : ''));
}

function renderCan(c){
  c = c || {};
  let txt, cls = '';
  if(!c.real){ txt = 'CAN: OFF (chỉ log Serial)'; }
  else if(!c.ready){ txt = 'CAN: INIT FAIL'; cls = 'bad'; }
  else {
    const names = ['STOPPED','RUNNING','BUS-OFF','RECOVERING'];
    txt = 'CAN: ' + (names[c.state] || '?');
    cls = (c.state === 1) ? ((c.tec >= 128 || c.rec >= 128) ? 'warn' : 'ok') : 'bad';
  }
  setPillState(byId('canPill'), txt, cls);
  byId('canTx').textContent = c.real ? (c.tx_ok + ' / ' + c.tx_fail) : '--';
  byId('canRx').textContent = c.real ? c.rx : '--';
  byId('canErr').textContent = c.real ? (c.tec + ' / ' + c.rec + ' / ' + c.busoff) : '--';
}

function renderState(s){
  if(!s) return;
  setPillState(byId('wifiPill'), 'WiFi: ' + (s.wifi&&s.wifi.connected?'CONNECTED':'DISCONNECTED'), (s.wifi&&s.wifi.connected)?'ok':'bad');
  byId('ipPill').textContent = 'IP: ' + ((s.wifi&&s.wifi.ip)||'--');
  byId('modePill').textContent = 'Mode: ' + (s.control.mode_name || '--');

  if(!modeDirty){
    setMode(s.control.mode || 0, false);
    if(document.activeElement !== byId('routeSel')) byId('routeSel').value = s.control.route;
  }
  setDirection(s.control.dir || 0);
  if(document.activeElement !== byId('vTarget')) byId('vTarget').value = s.control.v;
  if(document.activeElement !== byId('steer')) byId('steer').value = s.control.s;
  byId('vTargetVal').textContent = '(' + byId('vTarget').value + '%)';
  byId('steerVal').textContent = '(' + byId('steer').value + ')';
  if(!cruiseDirty){
    if(document.activeElement !== byId('cruiseSpeed')) byId('cruiseSpeed').value = s.control.cruise_speed;
    if(document.activeElement !== byId('cruiseEnable')) byId('cruiseEnable').value = s.control.cruise_en;
  }

  const t = s.telem, d = s.diag || {};
  byId('speed').textContent = t.has_odom ? fmt(t.speed,0) : '--';
  byId('dist').textContent  = t.has_odom ? fmt(t.dist,0) : '--';
  byId('pitch').textContent = t.has_pitch ? fmt(t.pitch,1) : '--';
  setStale('mSpeed', t.has_odom && t.odom_stale);
  setStale('mDist',  t.has_odom && t.odom_stale);
  setStale('mPitch', t.has_pitch && t.pitch_stale);

  byId('battV').textContent = t.has_batt ? fmt(t.batt_v,1) : '--';
  byId('battPct').textContent = t.has_batt ? fmt(t.batt_pct,0) : '--';
  byId('battBar').style.width = (t.has_batt ? Math.max(0,Math.min(100,t.batt_pct)) : 0) + '%';
  setStale('mBatt', t.has_batt && t.batt_stale);

  byId('tofF').textContent = t.has_tof ? tofTxt(t.tof_f) : '-- cm';
  byId('tofL').textContent = t.has_tof ? tofTxt(t.tof_l) : '-- cm';
  byId('tofR').textContent = t.has_tof ? tofTxt(t.tof_r) : '-- cm';
  byId('tofF').className = 'mono ' + (d.danger_front ? 'dangerText' : '');
  byId('tofL').className = 'mono ' + (d.danger_left ? 'dangerText' : '');
  byId('tofR').className = 'mono ' + (d.danger_right ? 'dangerText' : '');
  setStale('mTof', t.has_tof && t.tof_stale);

  byId('aebState').textContent = t.has_aeb ? (t.aeb ? 'ACTIVE (BRAKE)' : 'RELEASED') : '--';
  byId('aebState').className = 'v ' + (t.has_aeb ? (t.aeb ? 'dangerText' : 'okText') : '');
  byId('aebDist').textContent = t.has_aeb ? t.aeb_d : '--';
  const n3 = (s.nodes && s.nodes[2]) ? s.nodes[2].state : '';
  setStale('mAeb', t.has_aeb && (n3==='OFFLINE'));

  byId('crashState').textContent = t.has_crash ? (t.crash ? 'CRASH DETECTED' : 'NO CRASH') : '--';
  byId('crashState').className = 'v ' + (t.has_crash ? (t.crash ? 'dangerText' : 'okText') : '');
  byId('crashAcc').textContent = t.has_crash ? t.crash_acc : '--';
  const n4 = (s.nodes && s.nodes[3]) ? s.nodes[3].state : '';
  setStale('mCrash', t.has_crash && (n4==='OFFLINE'));

  const nodes = s.nodes || [];
  for(let i=0;i<4;i++){
    const n = nodes[i] || {};
    const info = 'status=' + (n.code!==undefined?('0x'+Number(n.code).toString(16).padStart(2,'0')):'--') + ' age=' + (n.age_ms>=0?(n.age_ms+'ms'):'--');
    setNodeBox('n'+(i+1), n.state || '--', info);
  }

  byId('curMode').textContent = (s.control.mode_name || '--') + ' (' + s.control.mode + ')';
  byId('curRoute').textContent = s.control.route;
  byId('curManual').textContent = s.control.v + '% / ' + s.control.s + ' / ' + s.control.dir_name + ' (' + s.control.dir + ')';
  byId('curCruise').textContent = s.control.cruise_speed + ' cm/s / en=' + s.control.cruise_en;
  byId('rssi').textContent = (s.wifi && s.wifi.rssi!==undefined) ? (s.wifi.rssi + ' dBm') : '--';
  byId('uptime').textContent = s.uptime_ms ? (Math.floor(s.uptime_ms/1000)+' s') : '--';

  renderCan(s.can);
  renderSim(s);
}

async function refreshState(){
  try{
    const s = await apiGet('/api/state');
    renderState(s);
  }catch(e){
    setPillState(byId('wifiPill'), 'WiFi/UI: LINK ERROR', 'bad');
  }
}

// ---------- AUTO MAP editor ----------
const AR = ['↑','→','↓','←'];   // 0=lên, 1=phải, 2=xuống, 3=trái
let rtPath = [], rtDirty = false, rtLoaded = false, rtCurId = '1';

function showTab(t){
  byId('tabMain').style.display = (t==='main') ? '' : 'none';
  byId('tabMap').style.display  = (t==='map')  ? '' : 'none';
  byId('tabBtnMain').classList.toggle('active', t==='main');
  byId('tabBtnMap').classList.toggle('active', t==='map');
  if(t==='map' && !rtLoaded){ rtLoaded = true; loadRoute(); }
}
async function postJson(path, params){
  const r = await fetch(path, {method:'POST', headers:{'Content-Type':'application/x-www-form-urlencoded'}, body:new URLSearchParams(params)});
  let j = {}; try{ j = await r.json(); }catch(e){}
  return {ok:r.ok, j:j};
}
function rtSay(text, cls){ const el = byId('rtMsg'); el.textContent = text; el.className = 'sub ' + (cls||''); }

// hướng đi từ ô a sang ô b (chỉ ô kề): 0=lên,1=phải,2=xuống,3=trái, -1 = không kề
function rtDir(a, b){
  const ra = Math.floor(a/10), ca = a%10, rb = Math.floor(b/10), cb = b%10;
  if(rb===ra-1 && cb===ca) return 0;
  if(rb===ra   && cb===ca+1) return 1;
  if(rb===ra+1 && cb===ca) return 2;
  if(rb===ra   && cb===ca-1) return 3;
  return -1;
}
// lệnh cho mỗi bước: F thẳng, R rẽ phải, L rẽ trái (so với hướng đi trước đó)
function rtCmds(path, heading){
  const out = []; let prev = -1;
  for(let i=1;i<path.length;i++){
    const d = rtDir(path[i-1], path[i]);
    const h = (i===1) ? (heading<=3 ? heading : d) : prev;
    const rel = (d - h + 4) % 4;
    out.push(rel===0 ? 'F' : (rel===1 ? 'R' : (rel===3 ? 'L' : 'U')));
    prev = d;
  }
  return out;
}

function buildMapUI(){
  let h = '';
  for(let i=0;i<100;i++) h += `<div class="cell" title="Ô ${i} (hàng ${Math.floor(i/10)}, cột ${i%10})" onclick="cellClick(${i})"></div>`;
  byId('mapGrid').innerHTML = h;
  renderMap();
}

function renderMap(){
  const heading = parseInt(byId('rtHeading').value, 10);
  const cmds = rtCmds(rtPath, heading);
  const n = rtPath.length;
  const cells = byId('mapGrid').children;
  for(let i=0;i<100;i++){
    const pos = rtPath.indexOf(i);
    let cls = 'cell', html = '';
    if(pos >= 0){
      cls += ' on';
      if(pos === 0) cls += ' start';
      if(pos === n-1 && n > 1) cls += ' end';
      const label = (pos===0) ? 'S' : ((pos===n-1) ? 'E' : String(pos+1));
      html = `<b>${label}</b>`;
      if(pos < n-1){
        html += `<span class="ar">${AR[rtDir(rtPath[pos], rtPath[pos+1])]}</span>`;
        const c = cmds[pos];
        if(c==='L' || c==='R') html += `<i class="tn">${c}</i>`;
      }
    }
    cells[i].className = cls;
    cells[i].innerHTML = html;
  }
  const steps = n > 1 ? n-1 : 0;
  const cF = cmds.filter(c=>c==='F').length, cL = cmds.filter(c=>c==='L').length, cR = cmds.filter(c=>c==='R').length;
  byId('rtCells').textContent = n;
  byId('rtSteps').textContent = steps + ' bước / ' + (steps*10) + ' cm';
  byId('rtCount').textContent = cF + ' / ' + cL + ' / ' + cR;
  byId('rtCmds').textContent = cmds.length ? cmds.join(' ') : '--';
  setPillState(byId('rtState'), rtDirty ? 'Chưa lưu' : 'Đã lưu', rtDirty ? 'warn' : 'ok');
}

function cellClick(i){
  const n = rtPath.length;
  if(n === 0){ rtPath.push(i); rtSay('Ô xuất phát: ' + i + '. Bấm tiếp ô kề để đi tiếp.', 'okText'); }
  else if(i === rtPath[n-1]){ rtPath.pop(); rtSay('Đã xóa ô cuối.', 'muted'); }
  else if(rtPath.indexOf(i) >= 0){ rtSay('Ô này đã nằm trong đường đi (không cho đi lại ô cũ).', 'warnText'); return; }
  else {
    const d = rtDir(rtPath[n-1], i);
    if(d < 0){ rtSay('Chỉ được chọn ô kề (trên/dưới/trái/phải) ô cuối cùng — mỗi ô là 1 bước 10 cm.', 'warnText'); return; }
    const h = parseInt(byId('rtHeading').value, 10);
    if(n === 1 && h <= 3 && d === (h+2)%4){ rtSay('Bước đầu tiên đi ngược hướng xe ban đầu (quay đầu 180°) — không hỗ trợ.', 'warnText'); return; }
    rtPath.push(i);
    rtSay('', '');
  }
  rtDirty = true;
  renderMap();
}
function rtUndo(){ if(rtPath.length){ rtPath.pop(); rtDirty = true; renderMap(); rtSay('', ''); } }
function rtClear(){ rtPath = []; rtDirty = true; renderMap(); rtSay('Đã xóa hết. Bấm "Lưu vào ESP32" để xóa route khỏi thiết bị.', 'muted'); }

function rtHeadingChanged(){
  const h = parseInt(byId('rtHeading').value, 10);
  if(rtPath.length >= 2 && h <= 3 && rtDir(rtPath[0], rtPath[1]) === (h+2)%4){
    rtSay('Bước đầu tiên đi ngược hướng xe ban đầu (quay đầu 180°) — không hỗ trợ.', 'warnText');
    byId('rtHeading').value = '4';
  }
  rtDirty = true;
  renderMap();
}
function onRouteSelChange(){
  const sel = byId('rtSel');
  if(rtDirty && !confirm('Có thay đổi chưa lưu. Bỏ qua và tải route khác?')){ sel.value = rtCurId; return; }
  rtCurId = sel.value;
  loadRoute();
}

async function loadRoute(){
  const id = byId('rtSel').value;
  try{
    const j = await apiGet('/api/route?id=' + id);
    rtPath = j.cells || [];
    byId('rtHeading').value = String(j.heading);
    rtDirty = false;
    renderMap();
    rtSay('Đã tải Route ' + id + ' từ thiết bị (' + rtPath.length + ' ô).', 'okText');
  }catch(e){ rtSay('Lỗi tải route: ' + e.message, 'dangerText'); }
}
async function saveRoute(){
  if(rtPath.length === 1){ rtSay('Cần ít nhất 2 ô (xuất phát + kết thúc). Muốn xóa route thì bấm "Xóa hết" rồi lưu.', 'warnText'); return; }
  const id = byId('rtSel').value;
  try{
    const r = await postJson('/api/route/save', {id:id, heading:byId('rtHeading').value, cells:rtPath.join(',')});
    if(r.ok && r.j.ok){ rtDirty = false; renderMap(); rtSay('Đã lưu Route ' + id + ' vào bộ nhớ ESP32 (còn sau khi khởi động lại).', 'okText'); }
    else rtSay('Lỗi lưu: ' + (r.j.err || 'không rõ'), 'dangerText');
  }catch(e){ rtSay('Lỗi kết nối: ' + e.message, 'dangerText'); }
}
async function sendRoute(){
  if(rtDirty){ rtSay('Hãy lưu route trước khi gửi (thiết bị gửi bản đã lưu).', 'warnText'); return; }
  const id = byId('rtSel').value;
  try{
    const r = await postJson('/api/route/send', {id:id});
    if(r.ok && r.j.ok) rtSay('Đã gửi Route ' + id + ': ' + r.j.frames + ' frame 0x140 (xem Serial).', 'okText');
    else rtSay('Lỗi gửi: ' + (r.j.err || 'không rõ'), 'dangerText');
  }catch(e){ rtSay('Lỗi kết nối: ' + e.message, 'dangerText'); }
}

buildTestUI();
buildMapUI();
setMode(0,false); setDirection(0); onManualChanged(false);
refreshState();
setInterval(refreshState, 700);
</script>
</body>
</html>
)rawliteral";

// =========================
// HTTP handlers
// =========================
void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void handleApiState() {
  lastWebMs = millis();   // keep-alive cho watchdog web
  String json;
  json.reserve(3600);

  uint32_t now = millis();
  json += "{";
  json += "\"wifi\":{";
  json += "\"connected\":"; json += jb(WiFi.status() == WL_CONNECTED);
  json += ",\"ip\":\""; json += WiFi.localIP().toString(); json += "\"";
  json += ",\"rssi\":"; json += (WiFi.status() == WL_CONNECTED ? String(WiFi.RSSI()) : "0");
  json += "}";

  json += ",\"can\":{";
  json += "\"real\":"; json += jb(CAN_USE_TWAI);
  json += ",\"ready\":"; json += jb(canReady);
  json += ",\"state\":"; json += String((int)canStateCode);
  json += ",\"tx_ok\":"; json += String((unsigned long)canTxOk);
  json += ",\"tx_fail\":"; json += String((unsigned long)canTxFail);
  json += ",\"rx\":"; json += String((unsigned long)canRxCount);
  json += ",\"tec\":"; json += String((unsigned long)canTec);
  json += ",\"rec\":"; json += String((unsigned long)canRec);
  json += ",\"busoff\":"; json += String((unsigned long)canBusOffCount);
  json += "}";

  json += ",\"control\":{";
  json += "\"mode\":"; json += String((int)control.mode);
  json += ",\"mode_name\":\""; json += modeName(control.mode); json += "\"";
  json += ",\"route\":"; json += String(control.routeId);
  json += ",\"v\":"; json += String(control.vTargetPct);
  json += ",\"s\":"; json += String((int)control.steer);
  json += ",\"dir\":"; json += String((int)control.direction);
  json += ",\"dir_name\":\""; json += dirName(control.direction); json += "\"";
  json += ",\"cruise_speed\":"; json += String(control.cruiseSpeedCmS);
  json += ",\"cruise_en\":"; json += String(control.cruiseEnable);
  json += "}";

  json += ",\"telem\":{";
  json += "\"has_odom\":"; json += jb(telem.hasOdom);
  json += ",\"odom_stale\":"; json += jb(isStale(telem.hasOdom, telem.odomMs, ODOM_TIMEOUT_MS, now));
  json += ",\"speed\":"; json += String(telem.speedCmS);
  json += ",\"dist\":"; json += String(telem.distanceCm);
  json += ",\"has_batt\":"; json += jb(telem.hasBattery);
  json += ",\"batt_stale\":"; json += jb(isStale(telem.hasBattery, telem.battMs, BATT_TIMEOUT_MS, now));
  json += ",\"batt_v\":"; json += String(telem.batteryVoltage, 2);
  json += ",\"batt_pct\":"; json += String(telem.batteryPct);
  json += ",\"has_tof\":"; json += jb(telem.hasTof);
  json += ",\"tof_stale\":"; json += jb(isStale(telem.hasTof, telem.tofMs, TOF_TIMEOUT_MS, now));
  json += ",\"tof_f\":"; json += String(telem.tofFrontCm);
  json += ",\"tof_l\":"; json += String(telem.tofLeftCm);
  json += ",\"tof_r\":"; json += String(telem.tofRightCm);
  json += ",\"has_pitch\":"; json += jb(telem.hasPitch);
  json += ",\"pitch_stale\":"; json += jb(isStale(telem.hasPitch, telem.pitchMs, PITCH_TIMEOUT_MS, now));
  json += ",\"pitch\":"; json += String(telem.pitchDeg, 2);
  json += ",\"has_aeb\":"; json += jb(telem.hasAeb);
  json += ",\"aeb\":"; json += jb(telem.aebActive);
  json += ",\"aeb_d\":"; json += String(telem.aebDistanceCm);
  json += ",\"has_crash\":"; json += jb(telem.hasCrash);
  json += ",\"crash\":"; json += jb(telem.crashDetected);
  json += ",\"crash_acc\":"; json += String((int)telem.crashPeakAccel);
  json += "}";

  json += ",\"diag\":{";
  json += "\"sensor_fault\":"; json += jb(sensorFaultNow(now));
  json += ",\"danger_front\":"; json += jb(dangerFrontNow(now));
  json += ",\"danger_left\":"; json += jb(dangerLeftNow(now));
  json += ",\"danger_right\":"; json += jb(dangerRightNow(now));
  json += ",\"failsafe\":"; json += jb(failsafeActive);
  json += "}";

  json += ",\"sim\":{";
  json += "\"en\":"; json += jb(sim.enabled);
  json += ",\"txbus\":"; json += jb(sim.txBus);
  json += ",\"log\":"; json += jb(logRxFrames);
  json += ",\"logtx\":"; json += jb(logTxPeriodic);
  json += ",\"fs\":"; json += jb(failsafeEnable);
  json += ",\"wd\":"; json += jb(webWatchdogEnable);
  json += ",\"nsim2\":"; json += jb(sim.node[1]);
  json += ",\"nsim3\":"; json += jb(sim.node[2]);
  json += ",\"nsim4\":"; json += jb(sim.node[3]);
  json += ",\"case_id\":"; json += String(sim.caseId);
  json += ",\"case_name\":\""; json += sim.caseName; json += "\"";
  json += ",\"n2lost\":"; json += jb(sim.lost[1]);
  json += ",\"n3lost\":"; json += jb(sim.lost[2]);
  json += ",\"n4lost\":"; json += jb(sim.lost[3]);
  json += ",\"n2err\":"; json += jb(sim.err[1]);
  json += ",\"n3err\":"; json += jb(sim.err[2]);
  json += ",\"n4err\":"; json += jb(sim.err[3]);
  json += ",\"stuck\":"; json += jb(sim.n3Stuck);
  json += ",\"flaky\":"; json += jb(sim.n3Flaky);
  json += ",\"hbslow\":"; json += jb(sim.n3HbSlow);
  json += ",\"noise\":"; json += jb(sim.n3Noise);
  json += ",\"flakyPct\":"; json += String(sim.flakyPct);
  json += ",\"tofF\":"; json += String(sim.tofF);
  json += ",\"tofL\":"; json += String(sim.tofL);
  json += ",\"tofR\":"; json += String(sim.tofR);
  json += ",\"battV\":"; json += String(sim.battV, 1);
  json += ",\"battPct\":"; json += String(sim.battPct);
  json += ",\"pitch\":"; json += String(sim.pitch, 1);
  json += "}";

  json += ",\"nodes\":[";
  for (int i = 0; i < 4; i++) {
    if (i) json += ",";
    String st = nodeStatusString(i);
    int age = hb[i].seen ? (int)(now - hb[i].lastRxMs) : -1;
    json += "{";
    json += "\"state\":\""; json += st; json += "\"";
    json += ",\"code\":"; json += String((unsigned)hb[i].status);
    json += ",\"age_ms\":"; json += String(age);
    json += "}";
  }
  json += "]";

  json += ",\"uptime_ms\":"; json += String(now);
  json += "}";

  server.send(200, "application/json; charset=utf-8", json);
}

void handleApiManual() {
  lastWebMs = millis();
  if (server.hasArg("v")) control.vTargetPct = (uint8_t)clampInt(server.arg("v").toInt(), 0, 100);
  if (server.hasArg("s")) control.steer = (int8_t)clampInt(server.arg("s").toInt(), -100, 100);
  if (server.hasArg("d")) control.direction = (DirectionCmd)clampInt(server.arg("d").toInt(), 0, 2);

  Serial.println("[WEB] Manual control updated");
  if (control.mode == MODE_MANUAL) {
    sendManualControlFrame();
  } else {
    Serial.println("  (State updated; 0x100 is only transmitted in MANUAL mode)");
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiMode() {
  lastWebMs = millis();
  if (server.hasArg("mode")) control.mode = (DriveMode)clampInt(server.arg("mode").toInt(), 0, 2);
  if (server.hasArg("route")) control.routeId = (uint8_t)clampInt(server.arg("route").toInt(), 1, 2);

  Serial.println("[WEB] Mode/Route command");
  sendAutoModeFrame();
  if (control.mode == MODE_MANUAL) sendManualControlFrame();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiCruise() {
  lastWebMs = millis();
  if (server.hasArg("speed")) control.cruiseSpeedCmS = (uint8_t)clampInt(server.arg("speed").toInt(), 0, 255);
  if (server.hasArg("enable")) control.cruiseEnable = (uint8_t)clampInt(server.arg("enable").toInt(), 0, 1);

  Serial.println("[WEB] Cruise set command");
  sendCruiseSetFrame();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiStop() {
  lastWebMs = millis();
  control.vTargetPct = 0;
  control.steer = 0;
  control.direction = DIR_STOP;
  Serial.println("[WEB] Emergency STOP (UI) -> manual command set to stop");
  sendManualControlFrame();
  server.send(200, "application/json", "{\"ok\":true}");
}

// ---- Simulation / test API ----
void handleApiSimCase() {
  int id = server.hasArg("id") ? server.arg("id").toInt() : 0;
  if (!simApplyCase(id)) { server.send(400, "application/json", "{\"ok\":false}"); return; }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiSimSet() {
  if (!server.hasArg("k") || !server.hasArg("v")) { server.send(400, "application/json", "{\"ok\":false}"); return; }
  String k = server.arg("k");
  String vs = server.arg("v");
  int v = vs.toInt();
  float fv = vs.toFloat();
  bool custom = true;   // true -> ten case chuyen thanh CUSTOM + tu bat SIM

  if (k == "enabled")       { simSetEnabled(v != 0); custom = false; }
  else if (k == "logrx")    { logRxFrames = (v != 0); custom = false; }
  else if (k == "logtx")    { logTxPeriodic = (v != 0); custom = false; }
  else if (k == "failsafe") { failsafeEnable = (v != 0); custom = false; Serial.printf("[SIM] Failsafe %s\n", failsafeEnable ? "ON" : "OFF"); }
  else if (k == "webwd")    { webWatchdogEnable = (v != 0); custom = false; Serial.printf("[SAFETY] Web watchdog %s\n", webWatchdogEnable ? "ON" : "OFF"); }
  else if (k == "txbus")    { sim.txBus = (v != 0); custom = false; Serial.printf("[SIM] Phat khung mo phong len bus CAN that: %s\n", sim.txBus ? "ON" : "OFF"); }
  else if (k == "nsim2")    { sim.node[1] = (v != 0); custom = false; Serial.printf("[SIM] Node 2: %s\n", sim.node[1] ? "MO PHONG" : "THAT"); }
  else if (k == "nsim3")    { sim.node[2] = (v != 0); custom = false; Serial.printf("[SIM] Node 3: %s\n", sim.node[2] ? "MO PHONG" : "THAT"); }
  else if (k == "nsim4")    { sim.node[3] = (v != 0); custom = false; Serial.printf("[SIM] Node 4: %s\n", sim.node[3] ? "MO PHONG" : "THAT"); }
  else {
    if (k == "n2lost")      sim.lost[1] = (v != 0);
    else if (k == "n3lost") sim.lost[2] = (v != 0);
    else if (k == "n4lost") sim.lost[3] = (v != 0);
    else if (k == "n2err")  sim.err[1] = (v != 0);
    else if (k == "n3err")  sim.err[2] = (v != 0);
    else if (k == "n4err")  sim.err[3] = (v != 0);
    else if (k == "stuck") {
      if (v != 0 && !sim.n3Stuck) { sim.stuckF = sim.tofF; sim.stuckL = sim.tofL; sim.stuckR = sim.tofR; }
      sim.n3Stuck = (v != 0);
    }
    else if (k == "flaky")    sim.n3Flaky = (v != 0);
    else if (k == "hbslow")   sim.n3HbSlow = (v != 0);
    else if (k == "noise")    sim.n3Noise = (v != 0);
    else if (k == "flakyPct") sim.flakyPct = (uint8_t)clampInt(v, 0, 100);
    else if (k == "tofF")     sim.tofF = (uint8_t)clampInt(v, 0, 255);
    else if (k == "tofL")     sim.tofL = (uint8_t)clampInt(v, 0, 255);
    else if (k == "tofR")     sim.tofR = (uint8_t)clampInt(v, 0, 255);
    else if (k == "battV")    sim.battV = clampF(fv, 0.0f, 25.0f);
    else if (k == "battPct")  sim.battPct = (uint8_t)clampInt(v, 0, 100);
    else if (k == "pitch")    sim.pitch = clampF(fv, -45.0f, 45.0f);
    else { server.send(400, "application/json", "{\"ok\":false}"); return; }

    if (!sim.enabled) simSetEnabled(true);
  }

  if (custom && sim.enabled) { sim.caseId = 0; sim.caseName = "CUSTOM"; }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiSimEvent() {
  String name = server.hasArg("name") ? server.arg("name") : "";
  if (!sim.enabled) simSetEnabled(true);
  if (name == "crash")            simSendCrash(true);
  else if (name == "crash_clear") simSendCrash(false);
  else { server.send(400, "application/json", "{\"ok\":false}"); return; }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleNotFound() {
  server.send(404, "text/plain; charset=utf-8", "Not found");
}

void setupWebServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/state", HTTP_GET, handleApiState);
  server.on("/api/manual", HTTP_POST, handleApiManual);
  server.on("/api/mode", HTTP_POST, handleApiMode);
  server.on("/api/cruise", HTTP_POST, handleApiCruise);
  server.on("/api/stop", HTTP_POST, handleApiStop);
  server.on("/api/sim/case", HTTP_POST, handleApiSimCase);
  server.on("/api/sim/set", HTTP_POST, handleApiSimSet);
  server.on("/api/sim/event", HTTP_POST, handleApiSimEvent);
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.println("[WEB] HTTP server started on port 80");
}

// =========================
// WiFi STA
// =========================
void connectWiFiSta() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);

  Serial.println();
  Serial.println("==============================================");
  Serial.println("ESP32-S3 CAN Gateway Web (Node 1) - REAL CAN");
  Serial.println("==============================================");
  Serial.printf("[WIFI] Connecting to SSID: %s\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start) < 20000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("[WIFI] Connected (STA)");
    Serial.print("[WIFI] IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("[WIFI] Connect timeout. Check SSID/password and ensure hotspot is ON.");
  }
}

// =========================
// Arduino setup/loop
// =========================
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 3000) delay(10);

  for (int i = 0; i < 4; i++) {
    hb[i].status = 0xFF;
    hb[i].lastRxMs = 0;
    hb[i].seen = false;
  }
  hb[0].status = 0x00;
  hb[0].seen = true;
  hb[0].lastRxMs = millis();

  randomSeed(micros());

  routesLoad();
  canInit();            // khoi dong CAN truoc de khong mat frame trong luc cho WiFi
  connectWiFiSta();
  routesRegisterWeb();
  setupWebServer();

  Serial.println("[SIM] SIM tat luc khoi dong. Node 3/4 chua co: dung bang TEST tren web (Case 1 + 'Phat khung gia len bus CAN that').");

  lastManualTxMs = millis();
  lastHeartbeatTxMs = millis();
  lastWebMs = millis();
}

void loop() {
  server.handleClient();

  uint32_t now = millis();

  canReceivePoll();
  canService(now);
  simTick(now);
  eventRepeatTick(now);

  static uint32_t lastSafety = 0;
  if (now - lastSafety >= 100) {
    lastSafety = now;
    failsafeCheck(now);
    webWatchdogCheck(now);
  }

  // 0x100 MANUAL_CONTROL @50ms (keep-alive, ke ca khi V=0) - chi o che do MANUAL
  if (control.mode == MODE_MANUAL && (now - lastManualTxMs >= MANUAL_TX_INTERVAL_MS)) {
    lastManualTxMs = now;
    txQuiet = !logTxPeriodic;
    sendManualControlFrame();
    txQuiet = false;
  }

  // 0x700 HEARTBEAT @200ms
  if (now - lastHeartbeatTxMs >= HEARTBEAT_TX_INTERVAL_MS) {
    lastHeartbeatTxMs = now;
    txQuiet = !logTxPeriodic;
    sendHeartbeatFrame();
    txQuiet = false;
  }

  static uint32_t lastWifiCheck = 0;
  if (now - lastWifiCheck > 5000) {
    lastWifiCheck = now;
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("[WIFI] Disconnected. Attempting reconnect...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }

  delay(1);
}