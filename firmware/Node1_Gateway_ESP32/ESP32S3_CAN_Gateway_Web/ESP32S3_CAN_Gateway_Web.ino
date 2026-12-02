/*
  ESP32-S3 CAN Gateway (Node 1) - ban rut gon: CHI MANUAL, CAN THAT
  - Board: ESP32S3 Dev Module, USB CDC On Boot: Enabled
  - WiFi: STA (hotspot)
  - CAN: TWAI 500 kbps, 11-bit ID -> SN65HVD230 (3.3V)
      GPIO9 = TXD (CTX -> chan D/TXD cua SN65HVD230)
      GPIO8 = RXD (CRX <- chan R/RXD cua SN65HVD230)
  - Phat: 0x100 MANUAL_CONTROL (50ms), 0x700 HEARTBEAT (200ms)
  - Nhan: 0x200 odometry (toc do, quang duong), 0x701 heartbeat Node 2
  - Watchdog web: mat ket noi web khi dang chay -> dung xe
  CANH BAO: slider dieu khien dong co that. Ke banh xe len khi thu.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "driver/twai.h"

// =========================
// Cau hinh
// =========================
const char* WIFI_SSID = "Xiaomi";
const char* WIFI_PASS = "34567890";

#define CAN_TX_PIN 9   // TXD
#define CAN_RX_PIN 8   // RXD

static const uint32_t CAN_ID_MANUAL_CONTROL = 0x100; // DLC3: V(0-100), Steer(int8), Dir(0/1/2)
static const uint32_t CAN_ID_ODOMETRY_SPEED = 0x200; // DLC4: speed(u16 cm/s), dist(u16 cm), little-endian
static const uint32_t CAN_ID_HEARTBEAT_N1   = 0x700;
static const uint32_t CAN_ID_HEARTBEAT_N2   = 0x701;

static const uint32_t MANUAL_TX_INTERVAL_MS    = 50;
static const uint32_t HEARTBEAT_TX_INTERVAL_MS = 200;
static const uint32_t HEARTBEAT_TIMEOUT_MS     = 600;
static const uint32_t ODOM_TIMEOUT_MS          = 150;
static const uint32_t WEB_WATCHDOG_MS          = 3000;

// =========================
// Trang thai
// =========================
enum DirectionCmd : uint8_t { DIR_STOP = 0, DIR_FWD = 1, DIR_REV = 2 };

uint8_t vTargetPct = 0;
int8_t  steer = 0;
uint8_t direction = DIR_STOP;

uint16_t speedCmS = 0, distanceCm = 0;
bool hasOdom = false;
uint32_t odomMs = 0;

bool n2Seen = false;
uint8_t n2Status = 0xFF;
uint32_t n2Ms = 0;

uint32_t lastManualTxMs = 0, lastHeartbeatTxMs = 0, lastWebMs = 0;

bool canReady = false;
uint8_t canStateCode = 255;   // 0 stopped, 1 running, 2 bus-off, 3 recovering
uint32_t canTxOk = 0, canTxFail = 0, canRxCount = 0, canBusOffCount = 0;
uint32_t canTec = 0, canRec = 0;

WebServer server(80);

// =========================
// Tien ich
// =========================
int clampInt(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
const char* jb(bool b) { return b ? "true" : "false"; }

// =========================
// CAN (TWAI)
// =========================
bool canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  g.tx_queue_len = 16;
  g.rx_queue_len = 32;
  g.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED | TWAI_ALERT_ERR_PASS | TWAI_ALERT_ERR_ACTIVE;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) != ESP_OK) { Serial.println("[CAN] driver_install FAILED"); return false; }
  if (twai_start() != ESP_OK)                    { Serial.println("[CAN] start FAILED");          return false; }
  canReady = true;
  Serial.printf("[CAN] TWAI started @500kbps (TX=GPIO%d, RX=GPIO%d)\n", CAN_TX_PIN, CAN_RX_PIN);
  return true;
}

bool canSend(uint32_t id, const uint8_t* data, uint8_t len) {
  if (!canReady) { canTxFail++; return false; }
  twai_message_t msg = {};
  msg.identifier = id;
  msg.data_length_code = len;
  for (uint8_t i = 0; i < len && i < 8; i++) msg.data[i] = data[i];
  if (twai_transmit(&msg, 0) != ESP_OK) { canTxFail++; return false; }
  canTxOk++;
  return true;
}

void canReceivePoll() {
  if (!canReady) return;
  twai_message_t msg;
  int guard = 0;
  while (guard++ < 32 && twai_receive(&msg, 0) == ESP_OK) {
    if (msg.rtr || msg.extd) continue;
    canRxCount++;
    uint32_t now = millis();
    if (msg.identifier == CAN_ID_ODOMETRY_SPEED && msg.data_length_code >= 4) {
      speedCmS   = (uint16_t)msg.data[0] | ((uint16_t)msg.data[1] << 8);
      distanceCm = (uint16_t)msg.data[2] | ((uint16_t)msg.data[3] << 8);
      hasOdom = true;
      odomMs = now;
    } else if (msg.identifier == CAN_ID_HEARTBEAT_N2 && msg.data_length_code >= 1) {
      n2Status = msg.data[0];
      n2Ms = now;
      n2Seen = true;
    }
  }
}

void canService(uint32_t now) {
  if (!canReady) return;
  uint32_t alerts = 0;
  while (twai_read_alerts(&alerts, 0) == ESP_OK) {
    if (alerts & TWAI_ALERT_BUS_OFF) {
      canBusOffCount++;
      Serial.println("[CAN] BUS-OFF -> recovery");
      twai_initiate_recovery();
    }
    if (alerts & TWAI_ALERT_BUS_RECOVERED) {
      Serial.println("[CAN] Recovered -> restart");
      twai_start();
    }
    if (alerts & TWAI_ALERT_ERR_PASS)   Serial.println("[CAN] ERROR-PASSIVE: kiem tra CAN_H/CAN_L, GND chung, tro 120R 2 dau, Node 2 co chay khong");
    if (alerts & TWAI_ALERT_ERR_ACTIVE) Serial.println("[CAN] ERROR-ACTIVE (bus OK)");
  }
  static uint32_t lastSt = 0;
  if (now - lastSt >= 200) {
    lastSt = now;
    twai_status_info_t info;
    if (twai_get_status_info(&info) == ESP_OK) {
      canStateCode = (uint8_t)info.state;
      canTec = info.tx_error_counter;
      canRec = info.rx_error_counter;
    }
  }
}

// =========================
// Phat khung
// =========================
void sendManualFrame() {
  uint8_t d[3] = { vTargetPct, (uint8_t)steer, direction };
  canSend(CAN_ID_MANUAL_CONTROL, d, 3);
}

void sendHeartbeat() {
  uint8_t d[1] = { (uint8_t)(WiFi.status() == WL_CONNECTED ? 0x00 : 0x01) };
  canSend(CAN_ID_HEARTBEAT_N1, d, 1);
}

void stopVehicle() {
  vTargetPct = 0;
  steer = 0;
  direction = DIR_STOP;
}

// Watchdog: dang chay ma khong con trang web nao poll -> dung xe
void webWatchdogCheck(uint32_t now) {
  bool moving = direction != DIR_STOP && vTargetPct > 0;
  if (moving && (now - lastWebMs) > WEB_WATCHDOG_MS) {
    stopVehicle();
    Serial.println("[WATCHDOG] Mat ket noi web khi dang chay -> STOP");
    sendManualFrame();
  }
}

// =========================
// Web UI
// =========================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Manual Control</title>
<style>
  :root { --bg:#0b1220; --card:#121a2b; --muted:#8aa0c2; --text:#e7eefc; --line:#22314d; }
  * { box-sizing:border-box; }
  body { margin:0; font-family:system-ui,Segoe UI,Roboto,Arial,sans-serif; background:var(--bg); color:var(--text); }
  .wrap { max-width:520px; margin:0 auto; padding:16px; }
  h1 { font-size:18px; margin:0 0 12px; }
  .card { background:var(--card); border:1px solid var(--line); border-radius:12px; padding:14px; margin-bottom:12px; }
  .row { display:flex; gap:8px; flex-wrap:wrap; margin-top:8px; }
  .pill { display:inline-block; padding:3px 9px; border-radius:999px; font-size:12px; border:1px solid var(--line); color:var(--muted); }
  .ok { color:#052; background:#a7f3d0; } .bad { color:#300; background:#fecaca; } .warn { color:#3a2500; background:#fde68a; }
  label { font-size:13px; color:var(--muted); display:block; margin:10px 0 4px; }
  input[type=range] { width:100%; }
  .btn { flex:1; background:#1e293b; color:#eaf2ff; border:1px solid #334155; border-radius:8px; padding:12px; font-weight:700; cursor:pointer; }
  .btn.active { outline:2px solid #22d3ee; background:#0b3b4a; }
  .btn.danger { background:#ef4444; border-color:#dc2626; color:#fff; }
  .kv { display:flex; justify-content:space-between; padding:5px 0; border-bottom:1px dashed #20304a; font-size:14px; }
  .kv:last-child { border:0; }
  .mono { font-family:ui-monospace,Consolas,monospace; }
  .warnText { color:#fcd34d; font-size:12px; }
</style>
</head>
<body>
<div class="wrap">
  <h1>ESP32-S3 CAN Gateway - Manual</h1>
  <div class="row" style="margin:0 0 12px;">
    <span id="canPill" class="pill">CAN: --</span>
    <span id="n2Pill" class="pill">Node 2: --</span>
    <span id="ipPill" class="pill mono">IP: --</span>
  </div>

  <div class="card">
    <div class="warnText">⚠ Điều khiển động cơ thật. Kê bánh xe lên khi thử.</div>
    <label>V_target (%) <span id="vVal" class="mono">(0)</span></label>
    <input id="v" type="range" min="0" max="100" value="0" oninput="changed()">
    <label>Steer (-100..+100) <span id="sVal" class="mono">(0)</span></label>
    <input id="s" type="range" min="-100" max="100" value="0" oninput="changed()">
    <div class="row"><button class="btn" onclick="centerSteer()">Steer = 0</button></div>
    <label>Direction</label>
    <div class="row">
      <button class="btn" id="d0" onclick="setDir(0)">Stop</button>
      <button class="btn" id="d1" onclick="setDir(1)">Forward</button>
      <button class="btn" id="d2" onclick="setDir(2)">Reverse</button>
    </div>
    <div class="row"><button class="btn danger" onclick="estop()">STOP KHẨN</button></div>
  </div>

  <div class="card">
    <div class="kv"><span>Tốc độ (0x200)</span><span class="mono"><span id="speed">--</span> cm/s</span></div>
    <div class="kv"><span>Quãng đường (0x200)</span><span class="mono"><span id="dist">--</span> cm</span></div>
    <div class="kv"><span>Lệnh hiện tại</span><span class="mono" id="cur">--</span></div>
    <div class="kv"><span>CAN TX ok / fail</span><span class="mono" id="tx">--</span></div>
    <div class="kv"><span>CAN RX</span><span class="mono" id="rx">--</span></div>
    <div class="kv"><span>TEC / REC / bus-off</span><span class="mono" id="err">--</span></div>
  </div>
</div>

<script>
let dir = 0;
const $ = id => document.getElementById(id);

function pill(el, text, cls){ el.textContent = text; el.className = 'pill ' + (cls||''); }

async function post(path, params){
  const r = await fetch(path, {method:'POST', headers:{'Content-Type':'application/x-www-form-urlencoded'}, body:new URLSearchParams(params)});
  return r.ok;
}
function paint(){
  $('vVal').textContent = '(' + $('v').value + ')';
  $('sVal').textContent = '(' + $('s').value + ')';
  [0,1,2].forEach(i => $('d'+i).classList.toggle('active', i===dir));
}
function send(){ post('/api/manual', {v:$('v').value, s:$('s').value, d:dir}).catch(()=>{}); }
function changed(){ paint(); send(); }
function setDir(d){ dir = d; paint(); send(); }
function centerSteer(){ $('s').value = 0; changed(); }
function estop(){
  $('v').value = 0; $('s').value = 0; dir = 0; paint();
  post('/api/stop', {}).catch(()=>{});
}

async function refresh(){
  try{
    const r = await fetch('/api/state', {cache:'no-store'});
    const s = await r.json();
    pill($('ipPill'), 'IP: ' + s.ip, '');
    const names = ['STOPPED','RUNNING','BUS-OFF','RECOVERING'];
    if(!s.can.ready) pill($('canPill'), 'CAN: INIT FAIL', 'bad');
    else pill($('canPill'), 'CAN: ' + (names[s.can.state]||'?'), s.can.state===1 ? ((s.can.tec>=128||s.can.rec>=128)?'warn':'ok') : 'bad');
    pill($('n2Pill'), 'Node 2: ' + s.n2, s.n2==='OK' ? 'ok' : (s.n2==='NO_DATA' ? 'warn' : 'bad'));
    $('speed').textContent = s.odom ? s.speed : '--';
    $('dist').textContent  = s.odom ? s.dist : '--';
    $('cur').textContent = s.v + '% / ' + s.s + ' / ' + ['STOP','FWD','REV'][s.d];
    $('tx').textContent = s.can.tx_ok + ' / ' + s.can.tx_fail;
    $('rx').textContent = s.can.rx;
    $('err').textContent = s.can.tec + ' / ' + s.can.rec + ' / ' + s.can.busoff;
    // dong bo khi ESP dung xe (watchdog) -- khong ghi de luc dang keo slider
    if(document.activeElement !== $('v')) $('v').value = s.v;
    if(document.activeElement !== $('s')) $('s').value = s.s;
    dir = s.d; paint();
  }catch(e){
    pill($('canPill'), 'LINK ERROR', 'bad');
  }
}
paint();
refresh();
setInterval(refresh, 500);
</script>
</body>
</html>
)rawliteral";

// =========================
// HTTP handlers
// =========================
void handleRoot() { server.send_P(200, "text/html; charset=utf-8", INDEX_HTML); }

const char* n2StateStr(uint32_t now) {
  if (!n2Seen) return "NO_DATA";
  if (now - n2Ms > HEARTBEAT_TIMEOUT_MS) return "OFFLINE";
  if (n2Status == 0x01) return "ERROR";
  return "OK";
}

void handleApiState() {
  lastWebMs = millis();   // keep-alive cho watchdog
  uint32_t now = millis();
  String j;
  j.reserve(600);
  j += "{\"ip\":\""; j += WiFi.localIP().toString(); j += "\"";
  j += ",\"v\":"; j += String(vTargetPct);
  j += ",\"s\":"; j += String((int)steer);
  j += ",\"d\":"; j += String(direction);
  j += ",\"odom\":"; j += jb(hasOdom && (now - odomMs) <= ODOM_TIMEOUT_MS);
  j += ",\"speed\":"; j += String(speedCmS);
  j += ",\"dist\":"; j += String(distanceCm);
  j += ",\"n2\":\""; j += n2StateStr(now); j += "\"";
  j += ",\"can\":{";
  j += "\"ready\":"; j += jb(canReady);
  j += ",\"state\":"; j += String((int)canStateCode);
  j += ",\"tx_ok\":"; j += String((unsigned long)canTxOk);
  j += ",\"tx_fail\":"; j += String((unsigned long)canTxFail);
  j += ",\"rx\":"; j += String((unsigned long)canRxCount);
  j += ",\"tec\":"; j += String((unsigned long)canTec);
  j += ",\"rec\":"; j += String((unsigned long)canRec);
  j += ",\"busoff\":"; j += String((unsigned long)canBusOffCount);
  j += "}}";
  server.send(200, "application/json; charset=utf-8", j);
}

void handleApiManual() {
  lastWebMs = millis();
  if (server.hasArg("v")) vTargetPct = (uint8_t)clampInt(server.arg("v").toInt(), 0, 100);
  if (server.hasArg("s")) steer      = (int8_t)clampInt(server.arg("s").toInt(), -100, 100);
  if (server.hasArg("d")) direction  = (uint8_t)clampInt(server.arg("d").toInt(), 0, 2);
  sendManualFrame();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleApiStop() {
  lastWebMs = millis();
  stopVehicle();
  Serial.println("[WEB] STOP khan");
  sendManualFrame();
  server.send(200, "application/json", "{\"ok\":true}");
}

void setupWebServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/state", HTTP_GET, handleApiState);
  server.on("/api/manual", HTTP_POST, handleApiManual);
  server.on("/api/stop", HTTP_POST, handleApiStop);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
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
  Serial.printf("[WIFI] Connecting to %s\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start) < 20000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WIFI] IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("[WIFI] Connect timeout. Kiem tra SSID/password va hotspot.");
  }
}

// =========================
// setup / loop
// =========================
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 3000) delay(10);

  canInit();            // khoi dong CAN truoc khi cho WiFi
  connectWiFiSta();
  setupWebServer();

  lastManualTxMs = lastHeartbeatTxMs = lastWebMs = millis();
}

void loop() {
  server.handleClient();
  uint32_t now = millis();

  canReceivePoll();
  canService(now);

  static uint32_t lastSafety = 0;
  if (now - lastSafety >= 100) {
    lastSafety = now;
    webWatchdogCheck(now);
  }

  // 0x100 @50ms (keep-alive, ke ca khi V=0)
  if (now - lastManualTxMs >= MANUAL_TX_INTERVAL_MS) {
    lastManualTxMs = now;
    sendManualFrame();
  }

  // 0x700 @200ms
  if (now - lastHeartbeatTxMs >= HEARTBEAT_TX_INTERVAL_MS) {
    lastHeartbeatTxMs = now;
    sendHeartbeat();
  }

  static uint32_t lastWifiCheck = 0;
  if (now - lastWifiCheck > 5000) {
    lastWifiCheck = now;
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("[WIFI] Mat ket noi, thu ket noi lai...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }

  delay(1);
}
