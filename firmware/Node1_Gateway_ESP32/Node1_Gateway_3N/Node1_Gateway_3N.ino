/*
 * PTMCAN Node 1, Manual three-node bench, ESP32-S3.
 * CAN 500 kbit/s, standard 11-bit: GPIO9 TXD, GPIO8 RXD (3.3 V logic).
 * Node 2: S32K144 with the three-node Manual ecu.c. Node 3: ADAS ToF.
 * Lease timeout 1000 ms. Manual command every 50 ms. Heartbeat every 200 ms.
 * TJA1050: level-shift its 5 V RXD output before connecting to ESP32-S3.
 * The ECU limits each wheel to 100% and decides whether motion is permitted.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_system.h>
#include <driver/twai.h>
#include <stdlib.h>
#include <string.h>

// STA hotspot and fallback AP settings from the original Node1 sketch.
static const char *WIFI_SSID = "Xiaomi";
static const char *WIFI_PASS = "34567890";
static const char *AP_SSID = "SmartCar-GW";
static const char *AP_PASS = "smartcar123";

static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html lang="vi"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>PTMCAN · Manual</title>
<style>
*{box-sizing:border-box}body{font:16px system-ui,sans-serif;color:#182e38;background:#eef3f4;max-width:48rem;margin:1.5rem auto;padding:0 1rem}
section{background:white;padding:1rem;margin:1rem 0;border-radius:10px}h1,h2{margin:.2rem 0 .7rem}h2{font-size:1.1rem}
button,input,select{font:inherit;padding:.55rem;margin:.25rem .15rem}button{cursor:pointer}button:disabled{cursor:default}
#stop{background:#a32422;color:white;border:0;font-weight:bold}output{display:block;margin:.55rem 0}label{display:inline-block}input{width:5rem}
table{width:100%;border-collapse:collapse}td,th{text-align:left;padding:.35rem;border-bottom:1px solid #ddd}
</style><h1>PTMCAN · Manual</h1>
<section><h2>Điều khiển</h2><button id="take">Nhận quyền</button><button id="release">Nhả quyền</button>
<button id="arm">ARM</button><button id="stop">STOP tất cả</button><output id="permit">Đang kết nối…</output>
<label>PWM % <input id="v" type="number" min="0" max="100" value="10"></label>
<label>Lái <input id="s" type="number" min="-100" max="100" value="0"></label>
<button id="forward">Tiến</button><button id="reverse">Lùi</button><button id="neutral">Dừng (giữ ARM)</button>
<output id="msg" aria-live="polite"></output></section>
<section><h2>Trạng thái xe</h2><table><tbody>
<tr><th>ECU · 0x210</th><td id="ecu">—</td></tr><tr><th>Lý do dừng</th><td id="why">—</td></tr>
<tr><th>Token ECU / Gateway</th><td id="tokens">—</td></tr><tr><th>Heartbeat N2 / N3</th><td id="hb">—</td></tr>
<tr><th>ToF trước / trái / phải</th><td id="tof">—</td></tr><tr><th>AEB trước</th><td id="aeb">—</td></tr>
<tr><th>Encoder / vận tốc</th><td id="speed">—</td></tr><tr><th>CAN</th><td id="bus">—</td></tr>
</tbody></table></section><script>
const el=id=>document.getElementById(id);
const states=['INIT','IDLE','RUN','AEB','FAILSAFE','CRASH'];
const reasons=['Đang chạy','Va chạm','Lỗi phần cứng / CAN','Đã STOP / chưa ARM','Heartbeat lỗi','ToF thiếu hoặc lỗi','Vật cản / AEB','Timeout Manual','Cảm biến chuyển động','PWM hoặc hướng bằng 0','Khóa đảo chiều','Mode / lệnh không hợp lệ'];
let sid='',state=null,busy=false,lastPoll=0,viewEpoch=0;
function buttons(){
 const live=state&&Date.now()-lastPoll<800, mine=!!sid&&live&&state.lease;
 el('take').disabled=!!sid||!live||state.lease;el('release').disabled=!sid;
 el('arm').disabled=busy||!mine||!state.canArm;
 for(const id of ['forward','reverse','neutral'])el(id).disabled=busy||!mine||!state.canDrive;
}
function render(j){
 state=j;lastPoll=Date.now();
 const cm=v=>v===null?'—':v===255?'Lỗi':v+' cm';
 el('permit').textContent=(sid?'Đang giữ quyền':j.lease?'Trình duyệt khác đang giữ quyền':'Chưa giữ quyền')+' · '+j.message;
 el('ecu').textContent=j.ecu===null?'Chưa có trạng thái mới':states[j.ecu]+' · '+(j.armed?'ARMED':'DISARMED');
 el('why').textContent=j.reason===null?'—':reasons[j.reason];el('tokens').textContent=(j.ecuToken??'—')+' / '+j.token;
 el('hb').textContent='N2 '+(j.hb2??'mất')+' / N3 '+(j.hb3??'mất');
 el('tof').textContent=j.tof.map(cm).join(' / ');el('aeb').textContent=j.aeb===null?'—':j.aeb?'DỪNG':'Thông thoáng';
 el('speed').textContent=j.encoder===null?'—':j.encoder?(j.speed===null?'Chờ 0x200':j.speed+' cm/s'):'Encoder chưa hợp lệ';
 el('bus').textContent=(j.can?'Online':'Offline')+' · RX '+j.rx+' · TX đã gửi vào driver '+j.tx;
 buttons();
}
async function post(path,fields={},owner=sid,keepalive=false){
 const body=new URLSearchParams(fields);if(owner)body.set('sid',owner);
 const r=await fetch('/api/'+path,{method:'POST',headers:{'X-SmartCar':'1'},body,cache:'no-store',keepalive});
 const j=await r.json();if(!r.ok){if(r.status===401&&sid===owner)sid='';throw Error(j.error||r.status)}return j;
}
async function action(fn){
 if(busy)return;busy=true;buttons();
 try{const j=await fn();el('msg').textContent=j.note||'Đã gửi'}catch(e){el('msg').textContent=e.message}
 finally{busy=false;buttons()}
}
el('take').onclick=()=>action(async()=>{const epoch=viewEpoch,j=await post('control/acquire');
 if(epoch!==viewEpoch||document.hidden){await post('control/release',{},j.sid);return {note:'Đã nhả quyền'}}
 sid=j.sid;return j});
el('release').onclick=()=>action(async()=>{const j=await post('control/release');sid='';return j});
el('arm').onclick=()=>action(()=>post('control/arm',{token:state.token}));
el('stop').onclick=async()=>{try{const j=await post('stop');el('msg').textContent=j.note}catch(e){el('msg').textContent=e.message}};
for(const [id,d] of [['forward',1],['reverse',2],['neutral',0]])el(id).onclick=()=>action(()=>
 post('manual',{v:d?el('v').value:0,s:d?el('s').value:0,d,token:state.token}));
async function poll(){
 try{const r=await fetch('/api/state',{cache:'no-store'});if(!r.ok)throw Error();render(await r.json())}
 catch{state=null;el('permit').textContent='Mất kết nối Gateway';buttons()}setTimeout(poll,200)
}
async function keep(){try{if(sid&&!document.hidden&&Date.now()-lastPoll<800)await post('control/keepalive')}catch(e){el('msg').textContent=e.message}setTimeout(keep,200)}
function leave(){viewEpoch++;if(!sid)return;const old=sid;sid='';buttons();post('control/release',{},old,true).catch(()=>{})}
document.addEventListener('visibilitychange',()=>{if(document.hidden)leave()});window.addEventListener('pagehide',leave);
buttons();poll();keep();setInterval(buttons,250);
</script></html>)HTML";

class Gateway {
public:
  WebServer web{ 80 };

  void begin() {
    Serial.begin(115200);
    openWifi();
    token = static_cast<uint8_t>(esp_random());
    resetStop("Khởi động");
    web.collectHeaders(headers, 1);
    web.on("/", HTTP_GET, [this] {
      web.send_P(200, "text/html; charset=utf-8", PAGE);
    });
    web.on("/api/state", HTTP_GET, [this] {
      sendState();
    });
    web.on("/api/control/acquire", HTTP_POST, [this] {
      acquire();
    });
    web.on("/api/control/keepalive", HTTP_POST, [this] {
      if (!authorize()) return;
      leaseAt = millis();
      ok(200, "OK");
    });
    web.on("/api/control/release", HTTP_POST, [this] {
      if (!authorize()) return;
      dropLease("Đã nhả quyền");
      ok(200, "Đã nhả quyền và gửi STOP");
    });
    web.on("/api/stop", HTTP_POST, [this] {
      if (!samePage()) return;
      resetStop("STOP từ web");
      ok(202, "Đã yêu cầu STOP");
    });
    web.on("/api/control/arm", HTTP_POST, [this] {
      armRequest();
    });
    web.on("/api/manual", HTTP_POST, [this] {
      manualRequest();
    });
    web.begin();
  }

  void run() {
    uint32_t now = millis();
    serviceCan(now);
    // Check old timestamps before draining the queue. A late status must
    // never revive an old motion command after a stall in HTTP handling.
    guard(now);
    if (online) {
      twai_message_t m{};
      for (unsigned i = 0; i < 64 && twai_receive(&m, 0) == ESP_OK; ++i) receive(m, now);
    }
    guard(now);
    if (online) transmit(now);
    web.handleClient();
    delay(1);
  }

private:
  struct Mark {
    bool seen = false;
    uint32_t at = 0;
    void set(uint32_t now) {
      seen = true;
      at = now;
    }
    bool fresh(uint32_t now, uint32_t limit) const {
      return seen && now - at <= limit;
    }
  };
  struct Reading {
    uint8_t b[5]{};
    Mark time;
    void set(const uint8_t *p, size_t n, uint32_t now) {
      memcpy(b, p, n);
      time.set(now);
    }
  };
  enum Phase { DISARMED,
               PREPARING,
               AWAIT_ARM,
               DRIVING };
  Phase phase = DISARMED;
  static constexpr uint32_t LEASE_MS = 1000, STATUS_MS = 300, TOF_MS = 300, HB_MS = 500;
  const char *headers[1] = { "X-SmartCar" };
  bool ap = false, installed = false, online = false, crash = false, stopAck = false;
  char sid[33]{};
  uint32_t leaseAt = 0, phaseAt = 0, neutralAt = 0, rxCount = 0, txCount = 0;
  uint8_t token = 0, stops = 0, pwm = 0, dir = 0;
  int8_t steer = 0;
  bool modeSent = false, neutralSent = false, manualDirty = false;
  Mark stopAt, modeAt, manualAt, hbAt, installAt;
  Reading ecu, aeb, dist, hb2, hb3, hb4, odom;
  const char *event = "Khởi động";

  void openWifi() {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) delay(100);
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("Gateway STA http://%s\n", WiFi.localIP().toString().c_str());
    } else {
      WiFi.mode(WIFI_AP);
      ap = WiFi.softAP(AP_SSID, AP_PASS);
      Serial.printf("Gateway AP %s  http://%s  %s\n", AP_SSID, WiFi.softAPIP().toString().c_str(), ap ? "OK" : "FAIL");
    }
  }
  bool link() const {
    return ap ? WiFi.softAPgetStationNum() > 0 : WiFi.status() == WL_CONNECTED;
  }
  bool leased(uint32_t now) const {
    return sid[0] && now - leaseAt <= LEASE_MS;
  }

  void resetStop(const char *why) {
    ++token;
    if (ecu.time.seen && token == ecu.b[4]) ++token;
    phase = DISARMED;
    pwm = dir = 0;
    steer = 0;
    stopAck = modeSent = neutralSent = false;
    stops = 3;
    stopAt.seen = modeAt.seen = false;
    manualDirty = true;
    event = why;
  }
  void dropLease(const char *why) {
    sid[0] = 0;
    hbAt.seen = false;
    resetStop(why);
  }

  void serviceCan(uint32_t now) {
    if (!installed && !installAt.fresh(now, 999)) {
      installAt.set(now);
      twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_9, GPIO_NUM_8, TWAI_MODE_NORMAL);
      g.tx_queue_len = 0;
      g.rx_queue_len = 64;
      g.alerts_enabled = TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_BUS_OFF;
      twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
      twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
      installed = twai_driver_install(&g, &t, &f) == ESP_OK;
    }
    twai_status_info_t st{};
    uint32_t alerts = 0;
    if (installed) twai_read_alerts(&alerts, 0);
    online = false;
    if (!installed || twai_get_status_info(&st) != ESP_OK) return;
    if (st.state == TWAI_STATE_BUS_OFF) {
      twai_initiate_recovery();
      return;
    }
    if (st.state == TWAI_STATE_STOPPED) {
      twai_start();
      return;
    }
    online = st.state == TWAI_STATE_RUNNING && !(alerts & (TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_BUS_OFF));
  }

  bool send(uint16_t id, uint8_t n, uint8_t b0, uint8_t b1 = 0, uint8_t b2 = 0) {
    twai_message_t m{};
    m.identifier = id;
    m.data_length_code = n;
    m.ss = 1;
    m.data[0] = b0;
    m.data[1] = b1;
    m.data[2] = b2;
    if (twai_transmit(&m, 0) != ESP_OK) return false;
    ++txCount;
    return true;
  }

  const char *sensorBlock(uint32_t now) const {
    if (crash) return "CRASH đã chốt";
    if (!hb2.time.fresh(now, HB_MS)) return "Chờ heartbeat Node 2 (0x701)";
    // In this ECU, code 1 means encoder unavailable, code 2 means hardware fault.
    if (hb2.b[0] > 1 || (hb2.b[0] == 1 && (ecu.b[3] & 2))) return "Lỗi heartbeat Node 2";
    if (!hb3.time.fresh(now, HB_MS)) return "Chờ heartbeat Node 3 (0x702)";
    if (hb3.b[0] != 0) return "Node 3 báo lỗi ToF";
    if (hb4.time.seen && (!hb4.time.fresh(now, HB_MS) || hb4.b[0])) return "Mất hoặc lỗi Node 4 đã tham gia";
    if (!dist.time.fresh(now, TOF_MS) || !aeb.time.fresh(now, TOF_MS)) return "Chờ 0x250 / 0x050";
    if (dist.b[0] == 255 || dist.b[1] == 255 || dist.b[2] == 255 || aeb.b[1] == 255) return "ToF không hợp lệ";
    if (aeb.b[0] || dist.b[0] < 15 || aeb.b[1] < 15) return "AEB phía trước";
    return nullptr;
  }

  const char *armBlock(uint32_t now) const {
    if (!online) return "CAN offline";
    if (!leased(now)) return "Chưa có quyền điều khiển";
    if (phase == DRIVING) return "Đã ARM";
    if (phase != DISARMED) return "Đang chờ ECU xác nhận ARM";
    if (!ecu.time.fresh(now, STATUS_MS)) return "Chờ trạng thái ECU 0x210";
    if (const char *why = sensorBlock(now)) return why;
    if (ecu.b[1] != 1 || (ecu.b[3] & 1)) return "Chờ ECU về IDLE và DISARMED";
    if (ecu.b[0] != 0 || !modeSent) return "Chờ ECU xác nhận Manual";
    if (stops || !stopAck || ecu.b[4] != token || !neutralSent) return "Chờ ECU xác nhận STOP";
    return nullptr;
  }

  void guard(uint32_t now) {
    if (sid[0] && (!online || !link() || !leased(now))) {
      dropLease("Mất kết nối hoặc hết thời hạn điều khiển");
    } else if (phase != DISARMED) {
      if (!ecu.time.fresh(now, STATUS_MS)) {
        resetStop("Mất 0x210, đã yêu cầu STOP");
        return;
      }
      if (const char *why = sensorBlock(now)) {
        resetStop(why);
        return;
      }
      if (phase != DRIVING && now - phaseAt > 1000) resetStop("ARM hết hạn, đã yêu cầu STOP");
    }
  }

  void receive(const twai_message_t &m, uint32_t now) {
    if (m.extd || m.rtr) return;
    ++rxCount;
    const uint8_t *d = m.data;
    const unsigned n = m.data_length_code;
    switch (m.identifier) {
      case 0x020:
        if (n == 2 && d[0] == 0xaa) crash = true;
        break;
      case 0x050:
        if (n == 2 && d[0] <= 1) aeb.set(d, n, now);
        else aeb.time.seen = false;
        break;
      case 0x250:
        if (n == 3) dist.set(d, n, now);
        else dist.time.seen = false;
        break;
      case 0x200:
        if (n == 4) odom.set(d, n, now);
        break;
      case 0x701:
        if (n == 1) hb2.set(d, n, now);
        else hb2.time.seen = false;
        break;
      case 0x702:
        if (n == 1) hb3.set(d, n, now);
        else hb3.time.seen = false;
        break;
      case 0x703:
        if (n == 1) hb4.set(d, n, now);
        break;
      case 0x210:
        if (n != 5 || d[0] > 2 || d[1] > 5 || d[2] > 11 || d[3] > 15) {
          ecu.time.seen = false;
          break;
        }
        ecu.set(d, n, now);
        if (phase == DRIVING && (!(d[3] & 1) || d[4] != token || d[0] != 0 || d[1] >= 3)) {
          resetStop("ECU đã disarm hoặc đổi phiên");
        } else if (phase == AWAIT_ARM && d[4] == token && (d[3] & 1) && d[0] == 0 && d[1] <= 2) {
          phase = DRIVING;
          event = "ARM đã được ECU xác nhận";
        } else if (phase != DISARMED && d[1] >= 3) {
          resetStop("ECU báo AEB / lỗi");
        } else if (phase == DISARMED && stopAck && ((d[3] & 1) || d[4] != token)) {
          resetStop("Đồng bộ lại STOP với ECU");
        } else if (stopAt.seen && !(d[3] & 1) && d[4] == token) {
          stopAck = true;
        }
        break;
      default: return;
    }
    // A short fault and recovery may both be in the same RX batch.
    if (phase != DISARMED) guard(now);
  }

  void transmit(uint32_t now) {
    // No TX queue: previous speed commands cannot wait behind a STOP.
    if ((stops && !stopAt.fresh(now, 49)) || (!stops && !stopAck && leased(now) && !stopAt.fresh(now, 249))) {
      if (send(0x030, 2, 0, token)) {
        if (stops) --stops;
        stopAt.set(now);
        neutralSent = false;
        manualDirty = true;
      }
      return;
    }
    if (!hbAt.fresh(now, 199)) {
      if (send(0x700, 1, leased(now) ? 0 : 1)) hbAt.set(now);
      return;
    }
    if (!leased(now)) return;
    if (stopAck && (!modeSent || (ecu.b[0] != 0 && !modeAt.fresh(now, 99)))) {
      if (send(0x120, 2, 0, 0)) {
        modeSent = true;
        modeAt.set(now);
      }
      return;
    }
    if (manualDirty || !manualAt.fresh(now, 49)) {
      bool go = phase == DRIVING;
      if (send(0x100, 3, go ? pwm : 0, go ? static_cast<uint8_t>(steer) : 0, go ? dir : 0)) {
        manualAt.set(now);
        manualDirty = false;
        if (!go && !neutralSent) {
          neutralSent = true;
          neutralAt = now;
        }
      }
      return;
    }
    if (phase == PREPARING && !stops && stopAck && neutralSent && now - neutralAt >= 20 && modeSent && ecu.b[0] == 0 && ecu.b[1] == 1 && !(ecu.b[3] & 1) && ecu.b[4] == token) {
      if (send(0x030, 2, 1, token)) {
        phase = AWAIT_ARM;
        phaseAt = now;
      }
    }
  }

  void json(int code, const String &s) {
    web.sendHeader("Cache-Control", "no-store");
    web.send(code, "application/json; charset=utf-8", s);
  }
  void error(int code, const char *why) {
    json(code, String("{\"error\":\"") + why + "\"}");
  }
  void ok(int code, const char *note) {
    json(code, String("{\"note\":\"") + note + "\"}");
  }
  bool samePage() {
    if (web.header("X-SmartCar") == "1") return true;
    error(403, "Thiếu X-SmartCar");
    return false;
  }
  bool authorize() {
    if (!samePage()) return false;
    guard(millis());
    if (!leased(millis()) || !web.hasArg("sid") || web.arg("sid") != String(sid)) {
      error(401, "Phiên điều khiển đã hết");
      return false;
    }
    return true;
  }
  bool number(const char *name, int lo, int hi, int &out) {
    if (!web.hasArg(name)) return false;
    String s = web.arg(name);
    s.trim();
    if (!s.length() || s.length() > 6) return false;
    char *end = nullptr;
    long v = strtol(s.c_str(), &end, 10);
    if (*end || v < lo || v > hi) return false;
    out = static_cast<int>(v);
    return true;
  }
  bool matchingToken() {
    int value;
    if (number("token", 0, 255, value) && value == token) return true;
    error(409, "Token cũ, hãy chờ trạng thái mới");
    return false;
  }
  void acquire() {
    if (!samePage()) return;
    uint32_t now = millis();
    guard(now);
    if (!online || !link()) {
      error(503, "Gateway chưa sẵn sàng");
      return;
    }
    if (leased(now)) {
      error(409, "Đã có trình duyệt giữ quyền");
      return;
    }
    for (unsigned i = 0; i < 4; ++i) snprintf(sid + 8 * i, 9, "%08lx", (unsigned long)esp_random());
    leaseAt = now;
    hbAt.seen = false;
    resetStop("Đã nhận quyền, đang chọn Manual");
    json(200, String("{\"sid\":\"") + sid + "\",\"note\":\"Đã nhận quyền, chờ ECU xác nhận STOP\"}");
  }
  void armRequest() {
    if (!authorize() || !matchingToken()) return;
    if (const char *why = armBlock(millis())) {
      error(409, why);
      return;
    }
    // A fault during an old STOP may have consumed that permit inside Node 2.
    // Issue one fresh STOP token for this explicit ARM and wait for neutral.
    resetStop("Đang xác nhận STOP trước ARM");
    phase = PREPARING;
    phaseAt = millis();
    ok(202, "Đã yêu cầu ARM, chờ phản hồi 0x210");
  }
  void manualRequest() {
    if (!authorize() || !matchingToken()) return;
    if (phase != DRIVING) {
      error(409, "Chờ ECU xác nhận ARM");
      return;
    }
    int v, s, d;
    if (!number("v", 0, 100, v) || !number("s", -100, 100, s) || !number("d", 0, 2, d)) {
      error(400, "PWM 0–100, lái -100…100, hướng 0/1/2");
      return;
    }
    pwm = v;
    steer = s;
    dir = d;
    manualDirty = true;
    ok(200, "Đã nhận lệnh Manual");
  }
  String value(bool valid, int v) const {
    return valid ? String(v) : String("null");
  }
  void sendState() {
    uint32_t now = millis();
    bool known = ecu.time.fresh(now, STATUS_MS), hasDist = dist.time.fresh(now, TOF_MS);
    bool enc = known && (ecu.b[3] & 2);
    const char *why = armBlock(now);
    String j;
    j.reserve(620);
    j = String("{\"lease\":") + (leased(now) ? "true" : "false") + ",\"can\":" + (online ? "true" : "false");
    j += String(",\"canArm\":") + (why ? "false" : "true") + ",\"canDrive\":" + (phase == DRIVING ? "true" : "false");
    j += String(",\"token\":") + String(token) + ",\"ecuToken\":" + value(known, ecu.b[4]);
    j += String(",\"ecu\":") + value(known, ecu.b[1]) + ",\"reason\":" + value(known, ecu.b[2]);
    j += String(",\"armed\":") + (known ? ((ecu.b[3] & 1) ? "true" : "false") : "null");
    j += String(",\"encoder\":") + (known ? (enc ? "true" : "false") : "null");
    uint16_t raw = odom.b[0] | (uint16_t(odom.b[1]) << 8);
    j += String(",\"speed\":") + value(enc && odom.time.fresh(now, 150), int16_t(raw));
    j += String(",\"tof\":[") + value(hasDist, dist.b[0]) + "," + value(hasDist, dist.b[1]) + "," + value(hasDist, dist.b[2]) + "]";
    j += String(",\"aeb\":") + value(aeb.time.fresh(now, TOF_MS), aeb.b[0]);
    j += String(",\"hb2\":") + value(hb2.time.fresh(now, HB_MS), hb2.b[0]) + ",\"hb3\":" + value(hb3.time.fresh(now, HB_MS), hb3.b[0]);
    j += String(",\"rx\":") + String(rxCount) + ",\"tx\":" + String(txCount) + ",\"message\":\"" + (why ? why : "Sẵn sàng ARM") + "\",\"event\":\"" + event + "\"}";
    json(200, j);
  }
};

static Gateway gateway;
void setup() {
  gateway.begin();
}
void loop() {
  gateway.run();
}
