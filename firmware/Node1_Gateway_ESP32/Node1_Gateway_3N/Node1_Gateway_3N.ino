/*
 * PTMCAN Node 1, Manual three-node bench, ESP32-S3.
 * CAN 500 kbit/s, standard 11-bit: GPIO9 TXD, GPIO8 RXD (3.3 V logic).
 * Node 2: S32K144 with the three-node Manual ecu.c. Node 3: ADAS ToF.
 * Lease timeout 1000 ms. Manual command every 50 ms. Heartbeat every 200 ms.
 * Web drive watchdog: while moving, the browser must resend /api/manual at
 * least every 400 ms (it sends every 100 ms), otherwise PWM/direction go to 0.
 * TJA1050: level-shift its 5 V RXD output before connecting to ESP32-S3.
 * The ECU limits each wheel to 100% and decides whether motion is permitted.
 *
 * Web UI: keyboard (W/A/S/D or arrows), touch/mouse pad, or an Xbox 360
 * controller through the browser Gamepad API (use Chrome or Edge; Firefox
 * only exposes gamepads on https pages).
 *
 * Đi theo quãng đường: nhập số cm trên web, Gateway gửi 0x150 DISTANCE_CMD
 * (lặp tối đa 5 lần/50 ms đến khi 0x151 báo đúng seq). Node 2 tự chạy vòng kín
 * bằng encoder và dừng đúng quãng đường, Gateway chỉ hiển thị 0x151. Lệnh chỉ
 * gửi khi đã ARM; STOP, mất quyền hoặc chạm cần lái đều làm xe dừng/hủy.
 *
 * Lộ trình 10×10: mỗi bước là một lệnh 0x150 (đi thẳng n ô = n × cạnh ô, rẽ = quay
 * tại chỗ, chiều 3/4), trang web chờ 0x151 báo Xong rồi mới gửi bước sau.
 * Cruise: chuyển ECU sang mode 1 (0x120), gửi tốc độ 0x130 mỗi 100 ms; ECU giữ tốc độ
 * bằng PID encoder và bù dốc bằng IMU Node 4 (0x300). STOP / lái tay / mất quyền = tắt.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_system.h>
#include <driver/twai.h>
#include <stdlib.h>
#include <string.h>

// Hiện trên đầu trang web và Serial lúc khởi động để biết ESP đang chạy bản nào.
#define GW_FW "v3 · lộ trình encoder + cruise"

// STA hotspot and fallback AP settings from the original Node1 sketch.
static const char *WIFI_SSID = "Xiaomi";
static const char *WIFI_PASS = "34567890";
static const char *AP_SSID = "SmartCar-GW";
static const char *AP_PASS = "smartcar123";

static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html lang="vi"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>PTMCAN · Lái tay</title>
<style>
:root{--bg:#0f1a20;--card:#17262e;--line:#284049;--ink:#e6f0f2;--mute:#8aa4ad;--acc:#3cc6a8;--rev:#f0a53c;--bad:#e5484d}
*{box-sizing:border-box}body{margin:0;font:15px system-ui,sans-serif;color:var(--ink);background:var(--bg)}
main{max-width:64rem;margin:0 auto;padding:1rem;display:grid;gap:1rem;grid-template-columns:1fr}
@media(min-width:860px){main{grid-template-columns:1.2fr 1fr}.wide{grid-column:1/-1}}
section{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:1rem}
h1{font-size:1.2rem;margin:0}h2{font-size:.8rem;text-transform:uppercase;letter-spacing:.08em;color:var(--mute);margin:0 0 .8rem}
header{display:flex;flex-wrap:wrap;gap:.5rem;align-items:center}header h1{margin-right:auto}h1 small{font-size:.7rem;font-weight:400;color:var(--mute)}
button{font:inherit;padding:.6rem .9rem;border-radius:9px;border:1px solid var(--line);background:#20343d;color:var(--ink);cursor:pointer}
button:disabled{opacity:.4;cursor:default}#arm{background:#1f5b4c;border-color:#2c7f6a}
#stop{background:var(--bad);border:0;font-weight:700;padding:.6rem 1.2rem}
.chip{display:inline-block;padding:.2rem .65rem;border-radius:99px;background:#20343d;color:var(--mute);font-size:.85rem;margin:.1rem 0}
.chip.on{background:#1f5b4c;color:#bff3e3}.chip.warn{background:#5a3d16;color:#ffd9a0}.chip.bad{background:#5c1f22;color:#ffc4c6}
.drive{display:grid;grid-template-columns:1fr auto;gap:1rem;align-items:center}
#pad{position:relative;aspect-ratio:1;max-width:320px;width:100%;margin:auto;border-radius:50%;background:radial-gradient(circle,#1d3039 0 60%,#152229 100%);border:2px solid var(--line);touch-action:none;cursor:grab;user-select:none}
#pad::before,#pad::after{content:"";position:absolute;background:var(--line)}
#pad::before{left:50%;top:8%;bottom:8%;width:1px}#pad::after{top:50%;left:8%;right:8%;height:1px}
#knob{position:absolute;width:22%;height:22%;left:39%;top:39%;border-radius:50%;background:var(--acc);box-shadow:0 0 18px #3cc6a880}
#pad.rev #knob{background:var(--rev);box-shadow:0 0 18px #f0a53c80}#pad.off #knob{background:#56707a;box-shadow:none}
.bar{width:26px;height:240px;border-radius:8px;background:#122027;border:1px solid var(--line);position:relative;overflow:hidden}
#thr{position:absolute;left:0;right:0;background:var(--acc)}.bar::after{content:"";position:absolute;left:0;right:0;top:50%;height:1px;background:var(--mute)}
.read{display:flex;justify-content:space-between;margin:.9rem 0 .2rem;font-variant-numeric:tabular-nums;color:var(--mute)}
.read b{display:block;font-size:1.5rem;color:var(--ink)}
.keys{display:grid;grid-template-columns:repeat(3,2.4rem);gap:.3rem;justify-content:center;margin-top:.7rem}
kbd{display:grid;place-items:center;height:2.4rem;border-radius:7px;border:1px solid var(--line);background:#122027;font:600 .9rem system-ui}
kbd.on{background:var(--acc);color:#062019}
label{display:flex;align-items:center;gap:.6rem;margin:.6rem 0}label span:first-child{width:6.5rem;color:var(--mute)}
input[type=range]{flex:1;accent-color:var(--acc)}select{flex:1;font:inherit;background:#122027;color:var(--ink);border:1px solid var(--line);border-radius:7px;padding:.4rem}
table{width:100%;border-collapse:collapse}td,th{text-align:left;padding:.4rem .2rem;border-bottom:1px solid var(--line)}th{color:var(--mute);font-weight:500}
.help{color:var(--mute);font-size:.85rem;line-height:1.6;margin:.8rem 0 0}output{display:block;margin-top:.5rem;color:var(--mute)}#drv{text-align:center}
.tabs{display:flex;gap:.4rem;margin-top:.9rem}.tab.on{background:var(--acc);color:#062019;border-color:var(--acc);font-weight:600}
.route{display:grid;gap:1.2rem}@media(min-width:860px){.route{grid-template-columns:auto 1fr}}
#grid{display:grid;grid-template-columns:repeat(10,1fr);gap:3px;width:min(100%,440px);touch-action:manipulation}
#grid button{aspect-ratio:1;padding:0;border-radius:5px;font-size:.85rem;font-weight:700;background:#122027}
#grid .p{background:#24506a}#grid .st{background:#1f5b4c}#grid .en{background:#8a2a2e}#grid .cur{outline:3px solid var(--rev);outline-offset:-3px}
.row{display:flex;flex-wrap:wrap;gap:.4rem;margin-top:.7rem}#rGo{background:#1f5b4c;border-color:#2c7f6a}
.route label span:first-child{width:9.5rem}input[type=number]{width:6.5rem;font:inherit;background:#122027;color:var(--ink);border:1px solid var(--line);border-radius:7px;padding:.4rem}
#plan{color:var(--mute);font-size:.9rem;line-height:1.6;margin-top:.5rem}#rStat{color:var(--ink)}
.dist{display:grid;gap:0 1.5rem;grid-template-columns:1fr}@media(min-width:860px){.dist{grid-template-columns:1fr 1fr}}
.go{background:#1f5b4c;border-color:#2c7f6a}
.prog{height:10px;border-radius:99px;background:#122027;border:1px solid var(--line);overflow:hidden;margin-top:.8rem}
#dbar{height:100%;width:0;background:var(--acc);transition:width .15s}
details{margin-top:.9rem}summary{cursor:pointer;color:var(--mute)}
</style><main>
<section class="wide"><header><h1>PTMCAN · Lái tay <small id="fw"></small></h1><button id="take">Nhận quyền</button><button id="release">Nhả quyền</button>
<button id="arm">ARM</button><button id="stop">STOP tất cả</button></header>
<output id="permit">Đang kết nối…</output><output id="msg" aria-live="polite"></output>
<nav class="tabs"><button class="tab on" data-t="drive">Lái tay</button><button class="tab" data-t="route">Lộ trình 10×10</button><button class="tab" data-t="dist">Đi theo quãng đường</button><button class="tab" data-t="cruise">Cruise</button></nav></section>
<section data-tab="drive"><h2>Lái</h2><div class="drive"><div id="pad" class="off"><div id="knob"></div></div><div class="bar"><div id="thr"></div></div></div>
<div class="read"><span>Ga<b id="rv">0%</b></span><span>Lái<b id="rs">0</b></span><span>Hướng<b id="rd">—</b></span></div>
<output id="drv">—</output>
<div class="keys"><span></span><kbd data-k="w">W</kbd><span></span><kbd data-k="a">A</kbd><kbd data-k="s">S</kbd><kbd data-k="d">D</kbd></div></section>
<section data-tab="drive"><h2>Thiết lập</h2><span id="gp" class="chip">Chưa thấy tay cầm</span> <span id="src" class="chip">Nguồn: —</span>
<label><span>Ga tối đa</span><input id="vmax" type="range" min="0" max="100" value="100"><b id="vmaxv">100%</b></label>
<label><span>Lái tối đa</span><input id="smax" type="range" min="0" max="100" value="70"><b id="smaxv">70</b></label>
<label><span>Kiểu tay cầm</span><select id="map"><option value="two">Cần trái lái · cần phải ga</option>
<option value="one">Một cần trái (lái + ga)</option><option value="trig">Cần trái lái · RT tiến / LT lùi</option></select></label>
<p class="help"><b>Bàn phím:</b> W/S hoặc ↑/↓ ga · A/D hoặc ←/→ lái · giữ Space phanh về 0 · R nhận quyền + ARM · Esc STOP<br>
<b>Tay cầm:</b> A nhận quyền + ARM · giữ B phanh về 0 · Back STOP · Start nhận quyền · LB/RB giảm/tăng ga tối đa</p></section>
<section class="wide" data-tab="route" hidden><h2>Lộ trình trên lưới 10×10</h2><div class="route"><div>
<div id="grid"></div><div class="row"><button id="rUndo">Hoàn tác</button><button id="rClear">Xóa</button>
<button id="rGo">Gửi lộ trình</button><button id="rHalt">Dừng lộ trình</button></div></div><div>
<label><span>Hướng xe lúc xuất phát</span><select id="rHead"><option value="0">↑ Lên</option><option value="1">→ Phải</option><option value="2">↓ Xuống</option><option value="3">← Trái</option></select></label>
<label><span>Cạnh mỗi ô (cm)</span><input id="rCell" type="number" min="5" max="200" step="0.5" value="30"></label>
<label><span>PWM đi thẳng %</span><input id="rV" type="number" min="1" max="100" value="60"></label>
<label><span>PWM khi quay %</span><input id="rTV" type="number" min="1" max="100" value="60"></label>
<label><span>Khoảng cách 2 bánh (cm)</span><input id="rTrack" type="number" min="5" max="40" step="0.1" value="13.5"></label>
<label><span>Hệ số quay</span><input id="rTK" type="number" min="0.5" max="2" step="0.01" value="1"></label>
<output id="rStat">Chạm một ô để chọn điểm xuất phát</output><div id="plan"></div>
<p class="help">Ô đầu là xuất phát (S), mỗi ô tiếp theo phải kề cạnh ô trước, ô cuối là đích (Đ). Chạm lại ô cuối để bỏ chọn.
Mỗi bước đo bằng encoder: đi thẳng n ô = n × cạnh ô; rẽ = quay tại chỗ 90° (2 bánh quay ngược chiều một cung
π × khoảng cách 2 bánh / 4). Xe dừng hẳn mới sang bước sau. Rẽ thiếu góc → tăng <b>Hệ số quay</b>, rẽ quá → giảm.
PWM tối thiểu, bù trớn, hệ số encoder lấy theo tab Đi theo quãng đường.
Khi chạy, mọi lệnh lái tay (phím, cần, B, Space) hoặc STOP sẽ hủy lộ trình ngay.</p></div></div></section>
<section class="wide" data-tab="cruise" hidden><h2>Cruise control · encoder + IMU</h2><div class="dist">
<label><span>Tốc độ đặt</span><input id="cv" type="range" min="5" max="60" value="20"><b id="cvv">20 cm/s</b></label>
<div class="row"><button id="con" class="go">Bật cruise</button><button id="coff">Tắt cruise</button></div></div>
<div class="read"><span>Đặt<b id="cset">—</b></span><span>Thực tế<b id="creal">—</b></span><span>Độ dốc IMU<b id="cpitch">—</b></span></div>
<output id="cmsg" aria-live="polite">Chọn tốc độ rồi bấm Bật cruise. Xe chạy thẳng và tự giữ tốc độ.</output>
<p class="help">ECU chuyển sang mode 1 (Cruise theo ICD): giữ tốc độ bằng PID theo encoder, bù độ dốc bằng IMU Node 4 (0x300),
giữ thẳng bằng chênh quãng đường 2 bánh. Kéo thanh tốc độ khi đang chạy để đổi tốc độ.
Lái tay, Space, nút B, STOP hoặc Tắt cruise đều dừng xe và quay về Manual. AEB phía trước vẫn hoạt động.
Cần Node 4 gửi IMU hợp lệ thì mới ARM được.</p></section>
<section class="wide" data-tab="dist" hidden><h2>Đi theo quãng đường · encoder</h2><div class="dist">
<label><span>Quãng đường</span><input id="dcm" type="number" min="1" max="500" step="0.5" value="10" inputmode="decimal"><b>cm</b></label>
<label><span>PWM tối đa</span><input id="dpmax" type="range" min="10" max="100" value="50"><b id="dpmaxv">50%</b></label></div>
<div class="row"><button id="dfwd" class="go">▲ Tiến</button><button id="drev">▼ Lùi</button><button id="dcancel">Hủy</button></div>
<div class="prog"><div id="dbar"></div></div>
<output id="dmsg" aria-live="polite">Nhập số cm rồi bấm Tiến hoặc Lùi. Nếu chưa ARM, trang tự nhận quyền và ARM trước.</output>
<details><summary>Hiệu chỉnh độ chính xác</summary><div class="dist">
<label><span>PWM tối thiểu</span><input id="dpmin" type="range" min="0" max="100" value="35"><b id="dpminv">35%</b></label>
<label><span>Bù trớn</span><input id="dlead" type="number" min="0" max="10" step="0.1" value="0.5"><b>cm</b></label>
<label><span>Hệ số encoder</span><input id="dk" type="number" min="0.5" max="2" step="0.001" value="1"></label>
<label><span>Đo thực tế</span><input id="dreal" type="number" min="0" step="0.1" placeholder="cm"><button id="dcal">Tính hệ số</button></label></div>
<p class="help" id="dhint"><b>PWM tối thiểu:</b> mức nhỏ nhất bánh còn quay, xe chậm dần về mức này khi gần đích ·
<b>Bù trớn:</b> cắt điện sớm bấy nhiêu cm vì xe còn trôi ·
<b>Hệ số encoder:</b> chạy 1 lần, đo bằng thước, nhập số đo rồi bấm Tính hệ số.</p></details></section>
<section class="wide"><h2>Trạng thái xe</h2><table><tbody>
<tr><th>ECU · 0x210</th><td id="ecu">—</td></tr><tr><th>Lý do dừng</th><td id="why">—</td></tr>
<tr><th>Token ECU / Gateway</th><td id="tokens">—</td></tr><tr><th>Heartbeat N2 / N3 / N4</th><td id="hb">—</td></tr>
<tr><th>ToF trước / trái / phải</th><td id="tof">—</td></tr><tr><th>AEB trước</th><td id="aeb">—</td></tr>
<tr><th>Encoder / vận tốc</th><td id="speed">—</td></tr><tr><th>IMU Node 4 · dốc / hướng</th><td id="imu">—</td></tr>
<tr><th>CAN</th><td id="bus">—</td></tr>
</tbody></table></section></main><script>
const el=id=>document.getElementById(id);
const store={get(k,d){try{const v=localStorage.getItem('sc.'+k);return v===null?d:v}catch{return d}},set(k,v){try{localStorage.setItem('sc.'+k,v)}catch{}}};
const states=['INIT','IDLE','RUN','AEB','FAILSAFE','CRASH'];
const reasons=['Đang chạy','Va chạm','Lỗi phần cứng / CAN','Đã STOP / chưa ARM','Heartbeat lỗi','ToF thiếu hoặc lỗi','Vật cản / AEB','Timeout Manual','Cảm biến chuyển động','PWM hoặc hướng bằng 0','Khóa đảo chiều','Mode / lệnh không hợp lệ'];
let sid='',state=null,busy=false,lastPoll=0,viewEpoch=0;
const live=()=>!!state&&Date.now()-lastPoll<800,mine=()=>!!sid&&live()&&state.lease,driving=()=>mine()&&state.canDrive;
function buttons(){
 el('take').disabled=!!sid||!live()||state.lease;el('release').disabled=!sid;
 el('arm').disabled=busy||!mine()||!state.canArm;
}
function render(j){
 state=j;lastPoll=Date.now();
 const cm=v=>v===null?'—':v===255?'Lỗi':v+' cm';
 el('permit').textContent=(sid?'Đang giữ quyền':j.lease?'Trình duyệt khác đang giữ quyền':'Chưa giữ quyền')+' · '+j.message;
 el('ecu').textContent=j.ecu===null?'Chưa có trạng thái mới':states[j.ecu]+' · '+(j.armed?'ARMED':'DISARMED');
 el('why').textContent=j.reason===null?'—':reasons[j.reason];el('tokens').textContent=(j.ecuToken??'—')+' / '+j.token;
 el('hb').textContent='N2 '+(j.hb2??'mất')+' / N3 '+(j.hb3??'mất')+' / N4 '+(j.hb4??'chưa có');
 el('tof').textContent=j.tof.map(cm).join(' / ');el('aeb').textContent=j.aeb===null?'—':j.aeb?'DỪNG':'Thông thoáng';
 el('speed').textContent=j.encoder===null?'—':j.encoder?(j.speed===null?'Chờ 0x200':j.speed+' cm/s'):'Encoder chưa hợp lệ';
 el('fw').textContent=j.fw||'';el('bus').textContent=(j.can?'Online':'Offline')+' · RX '+j.rx+' · TX đã gửi vào driver '+j.tx;
 el('imu').textContent=j.pitch===null&&j.yaw===null?'Chưa có 0x300 / 0x310 hợp lệ':
  (j.pitch===null?'—':(j.pitch/10).toFixed(1)+'°')+' / '+(j.yaw===null?'—':(j.yaw/10).toFixed(1)+'°');
 buttons();renderDist(j);renderCruise(j);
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
function doTake(){if(el('take').disabled)return;action(async()=>{const epoch=viewEpoch,j=await post('control/acquire');
 if(epoch!==viewEpoch||document.hidden){await post('control/release',{},j.sid);return {note:'Đã nhả quyền'}}
 sid=j.sid;return j})}
function doArm(){if(!el('arm').disabled)action(()=>post('control/arm',{token:state.token}))}
// One-button ARM (gamepad A / key R): take control if needed, then ARM as soon as the gateway allows it.
let armWish=0,wasDriving=false,lastPad=null;
function wantArm(){if(driving())return;armWish=performance.now()+4000;el('msg').textContent='Đang nhận quyền và ARM…';if(!sid)doTake()}
function armStep(now){
 if(!armWish)return;
 if(driving()){armWish=0;return}
 if(now>armWish){armWish=0;el('msg').textContent='Chưa ARM được: '+(state?state.message:'mất kết nối');return}
 if(!busy&&!el('arm').disabled){armWish=0;doArm()}
}
function rumble(ms,strong){try{lastPad?.vibrationActuator?.playEffect('dual-rumble',{duration:ms,strongMagnitude:strong,weakMagnitude:.6})}catch{}}
async function doStop(){armWish=0;cruiseWish=null;haltRoute('Đã STOP, lộ trình bị hủy');try{const j=await post('stop');el('msg').textContent=j.note}catch(e){el('msg').textContent=e.message}}
el('take').onclick=doTake;el('arm').onclick=doArm;el('stop').onclick=doStop;
el('release').onclick=()=>action(async()=>{const j=await post('control/release');sid='';return j});

// ---------- Input: keyboard, touch/mouse pad, gamepad ----------
const keys=new Set(),KEY={w:'w',arrowup:'w',s:'s',arrowdown:'s',a:'a',arrowleft:'a',d:'d',arrowright:'d',' ':' '};
addEventListener('keydown',e=>{
 const k=e.key.toLowerCase();
 if(k==='escape'){doStop();return}
 if(e.target.closest('input,select,textarea'))return;
 if(KEY[k]){keys.add(KEY[k]);e.preventDefault()}else if(k==='r'&&!e.repeat)wantArm();
});
addEventListener('keyup',e=>keys.delete(KEY[e.key.toLowerCase()]));
addEventListener('blur',()=>{keys.clear();pad=null});
for(const id of ['vmax','smax','map','dpmax','dpmin'])el(id).addEventListener('change',e=>e.target.blur());
function labels(){el('vmaxv').textContent=el('vmax').value+'%';el('smaxv').textContent=el('smax').value}
el('vmax').oninput=el('smax').oninput=labels;
function bump(n){el('vmax').value=Math.max(0,Math.min(100,+el('vmax').value+n));labels()}

let pad=null;const padEl=el('pad');
function padAt(e){const r=padEl.getBoundingClientRect();let x=(e.clientX-r.left)/r.width*2-1,y=(e.clientY-r.top)/r.height*2-1;
 const m=Math.hypot(x,y);if(m>1){x/=m;y/=m}pad={t:-y,s:x}}
padEl.onpointerdown=e=>{padEl.setPointerCapture(e.pointerId);padAt(e)};
padEl.onpointermove=e=>{if(pad)padAt(e)};
padEl.onpointerup=padEl.onpointercancel=()=>{pad=null};

const DZ=.15,curve=x=>.35*x+.65*x*x*x;
const dz1=x=>{const a=Math.abs(x);return a<DZ?0:Math.sign(x)*Math.min(1,(a-DZ)/(1-DZ))};
function dz2(x,y){const m=Math.hypot(x,y);if(m<DZ)return[0,0];const k=Math.min(1,(m-DZ)/(1-DZ))/m;return[x*k,y*k]}
let prevBtn=[];
function readGamepad(){
 if(!navigator.getGamepads)return {err:true};
 const g=[...navigator.getGamepads()].find(p=>p&&p.connected);
 if(!g){prevBtn=[];lastPad=null;return null}
 lastPad=g;
 const ax=i=>g.axes[i]||0,bv=i=>g.buttons[i]?g.buttons[i].value:0,pr=g.buttons.map(b=>b.pressed);
 const edge=i=>pr[i]&&!prevBtn[i];
 if(edge(0))wantArm();if(edge(8))doStop();if(edge(9)&&!sid)doTake();if(edge(4))bump(-5);if(edge(5))bump(5);
 prevBtn=pr;
 let t,s;const mode=el('map').value;
 if(mode==='one'){const[x,y]=dz2(ax(0),ax(1));s=x;t=-y}
 else{s=dz1(ax(0));t=mode==='two'?-dz1(ax(3)):bv(7)-bv(6);if(mode==='trig'&&Math.abs(t)<.06)t=0}
 return {name:g.id,std:g.mapping==='standard',t:curve(t),s:curve(s),brake:!!pr[1],active:!!(t||s)};
}
const approach=(x,to,up,down,dt)=>{const r=(to===0||to*x<0?down:up)*dt;return x<to?Math.min(to,x+r):Math.max(to,x-r)};

// ---------- Drive command sender ----------
const REV_GAP=300;
let kb={t:0,s:0},cmd={t:0,s:0},sent=null,sentAt=0,inflight=false,curDir=0,prevDir=0,zeroAt=0,lock=false;
function target(now){
 if(route.run||inCruise()){lock=false;return NEU}
 const max=+el('vmax').value,smax=+el('smax').value;
 let v=Math.round(Math.abs(cmd.t)*max),d=v?(cmd.t>0?1:2):0;
 lock=false;
 // Never jump straight from forward to reverse: send neutral and wait first.
 if(d&&prevDir&&d!==prevDir&&(curDir||now-zeroAt<REV_GAP)){d=0;lock=true}
 return d?{v,s:Math.round(cmd.s*smax),d}:{v:0,s:0,d:0};
}
function drive(now){
 const w=target(now);
 if(!driving()||inCruise()){sent=null;curDir=prevDir=0;return w}
 const same=sent&&sent.v===w.v&&sent.s===w.s&&sent.d===w.d;
 // While moving, resend every 100 ms: the gateway zeroes PWM after 400 ms without a command.
 if(inflight||now-sentAt<50||(same&&!(w.d&&now-sentAt>=100)))return w;
 inflight=true;sent=w;sentAt=now;
 post('manual',{v:w.v,s:w.s,d:w.d,token:state.token})
  .then(()=>{if(w.d!==curDir){if(w.d)prevDir=w.d;else zeroAt=performance.now();curDir=w.d}})
  .catch(e=>{sent=null;el('msg').textContent='Lệnh lái: '+e.message})
  .finally(()=>{inflight=false});
 return w;
}

let lastFrame=performance.now();
function frame(now){
 const dt=Math.min(.1,(now-lastFrame)/1000);lastFrame=now;
 const g=readGamepad(),ok=driving();
 const tt=(keys.has('w')?1:0)-(keys.has('s')?1:0),ts=(keys.has('d')?1:0)-(keys.has('a')?1:0);
 kb.t=ok?approach(kb.t,tt,1.2,3,dt):0;kb.s=ok?approach(kb.s,ts,3,5,dt):0;
 let src='—';cmd={t:0,s:0};
 if(g&&g.active){cmd=g;src='Tay cầm'}else if(pad){cmd=pad;src='Chạm / chuột'}else if(kb.t||kb.s||tt||ts){cmd=kb;src='Bàn phím'}
 if(keys.has(' ')||(g&&g.brake)){cmd={t:0,s:0};kb.t=0;src='Phanh'}
 const manual=!!(g&&(g.active||g.brake))||!!pad||keys.size>0;
 routeStep(now,manual);cruiseStep(now,manual);
 if(route.run)src='Lộ trình';else if(inCruise())src='Cruise';
 const w=drive(now);
 armStep(now);distStep(now);
 if(ok!==wasDriving){wasDriving=ok;ok?rumble(180,.8):rumble(400,.3)}
 // Draw
 el('knob').style.left=(39+cmd.s*39)+'%';el('knob').style.top=(39-cmd.t*39)+'%';
 padEl.className=!ok?'off':cmd.t<0?'rev':'';
 const f=el('thr');f.style.height=Math.abs(cmd.t)*50+'%';f.style.top=cmd.t>=0?(50-cmd.t*50)+'%':'50%';
 f.style.background=cmd.t<0?'var(--rev)':'var(--acc)';
 el('rv').textContent=w.v+'%';el('rs').textContent=w.s;el('rd').textContent=['Dừng','Tiến','Lùi'][w.d];
 const moving=!!(state&&state.dist&&(state.dist.st===1||state.dist.st===2));
 el('drv').textContent=route.run?'Đang chạy lộ trình theo encoder':inCruise()?'Đang cruise · chạm cần lái hoặc Space để tắt':moving?'Đang đi theo quãng đường · chạm cần lái để giành lại':armWish?'Đang chờ ECU cho phép ARM…':!mine()?'Nhấn A (tay cầm) hoặc R để nhận quyền và ARM':!ok?'Chưa ARM, lệnh lái chưa được gửi':lock?'Khóa đảo chiều: về 0 rồi mới đổi hướng':'Đang lái · gửi lệnh mỗi 100 ms';
 for(const k of document.querySelectorAll('kbd'))k.classList.toggle('on',keys.has(k.dataset.k));
 const gp=el('gp');
 if(g&&g.err){gp.className='chip bad';gp.textContent='Trình duyệt chặn Gamepad API, dùng Chrome/Edge'}
 else if(g){gp.className=g.std?'chip on':'chip warn';gp.textContent=(g.std?'🎮 ':'⚠ Mapping lạ: ')+g.name.slice(0,32)}
 else{gp.className='chip';gp.textContent='Cắm tay cầm rồi nhấn một nút'}
 el('src').textContent='Nguồn: '+src;
 requestAnimationFrame(frame);
}
addEventListener('gamepaddisconnected',()=>{prevBtn=[];el('msg').textContent='Tay cầm đã ngắt, lệnh về 0'});

// ---------- Tabs ----------
for(const t of document.querySelectorAll('.tab'))t.onclick=()=>{
 for(const x of document.querySelectorAll('.tab'))x.classList.toggle('on',x===t);
 for(const s of document.querySelectorAll('[data-tab]'))s.hidden=s.dataset.tab!==t.dataset.t;t.blur()};

// ---------- Lộ trình 10x10 theo khoảng cách (encoder) ----------
// Heading 0 up, 1 right, 2 down, 3 left. Row 0 is the top row.
// Mỗi bước là một lệnh 0x150: đi thẳng n ô = n × cạnh ô; rẽ = quay tại chỗ (chiều 3 trái / 4 phải),
// mỗi bánh đi cung pi × khoảng cách 2 bánh × góc / 360. Chờ 0x151 báo Xong mới gửi bước sau.
const H=[[-1,0],[0,1],[1,0],[0,-1]],ARW='↑→↓←',NEU={v:0,s:0,d:0},PAUSE_MS=400;
const route={run:false,seg:[],i:0,phase:'',seq:null,at:0,busy:false,cur:null};
let path=[],routePending=false;const cells=[];
const rc=i=>[Math.floor(i/10),i%10];
function headOf(a,b){const[r1,c1]=rc(a),[r2,c2]=rc(b);return H.findIndex(([dr,dc])=>r1+dr===r2&&c1+dc===c2)}
const num=(id,lo,hi)=>{const v=Math.round(+el(id).value);return isNaN(v)?lo:Math.max(lo,Math.min(hi,v))};
const numf=(id,lo,hi,def)=>{const v=+el(id).value;return isNaN(v)||!el(id).value?def:Math.max(lo,Math.min(hi,v))};
const rmsg=t=>{if(el('rStat').textContent!==t)el('rStat').textContent=t};
function pick(i){
 if(route.run||routePending)return;
 const last=path[path.length-1];
 if(!path.length)path.push(i);
 else if(i===last)path.pop();
 else if(path.includes(i))return rmsg('Ô này đã nằm trong lộ trình');
 else if(headOf(last,i)<0)return rmsg('Chỉ chọn được ô kề cạnh ô cuối cùng');
 else path.push(i);
 rmsg(path.length?path.length+' ô đã chọn':'Chạm một ô để chọn điểm xuất phát');drawGrid();
}
function plan(){
 const seg=[],txt=[];let h=+el('rHead').value,cm=0,turns=0;
 const cell=numf('rCell',5,200,30),gv=num('rV',1,100),tv=num('rTV',1,100),track=numf('rTrack',5,40,13.5),tk=numf('rTK',.5,2,1);
 for(let k=1;k<path.length;){
  const need=headOf(path[k-1],path[k]),diff=(need-h+4)%4;
  if(diff){
   const deg=diff===2?180:90;
   seg.push({kind:'turn',d:diff===3?3:4,cm:Math.PI*track*deg/360*tk,pmax:tv,at:k-1,
             txt:diff===2?'Quay đầu 180°':diff===1?'Rẽ phải 90°':'Rẽ trái 90°'});
   txt.push(diff===2?'Quay đầu':diff===1?'Rẽ phải':'Rẽ trái');h=need;turns++;
  }
  let n=0;while(k<path.length&&headOf(path[k-1],path[k])===h){n++;k++}
  seg.push({kind:'go',d:1,cm:n*cell,pmax:gv,at:k-1-n,n,cell,txt:'Đi thẳng '+n+' ô ('+(+(n*cell).toFixed(1))+' cm)'});
  txt.push('Thẳng '+n+' ô');cm+=n*cell;
 }
 return {seg,txt,cm,turns};
}
// Tham số lệnh 0x150 cho một bước (đơn vị encoder, như tab Đi theo quãng đường).
function segParams(s){
 const k=kf(),pmin=Math.min(+el('dpmin').value,s.pmax);
 const lead=Math.round(Math.max(0,Math.min(10,+el('dlead').value||0))*10);
 const mm=Math.max(10,Math.min(5000,Math.round(s.cm*10/k)));
 return {mm,d:s.d,pmax:s.pmax,pmin,lead};
}
function drawGrid(){
 cells.forEach(b=>{b.className='';b.textContent=''});
 path.forEach((i,k)=>{cells[i].className='p';cells[i].textContent=k===0?'S':k===path.length-1?'Đ':ARW[headOf(i,path[k+1])]});
 if(path.length){cells[path[0]].className='st';if(path.length>1)cells[path[path.length-1]].className='en'}
 if(route.run&&route.cur!=null)cells[path[route.cur]].classList.add('cur');
 const p=path.length>1?plan():null;
 el('plan').textContent=p?p.txt.join(' → ')+' · đi thẳng '+(+p.cm.toFixed(1))+' cm, '+p.turns+' lần quay':'';
 el('rGo').disabled=path.length<2||route.run||routePending;el('rHalt').disabled=!route.run&&!routePending;
 el('rUndo').disabled=el('rClear').disabled=!path.length||route.run||routePending;
}
// Gọi wantArm() lặp lại (tối đa mỗi 1,5 s) cho tới khi ECU xác nhận ARM: một lần ARM có thể
// trượt vì token cũ hoặc ECU chưa sẵn sàng, và trạng thái trên trang chỉ cập nhật mỗi 200 ms.
function ensureArm(now,o){if(!driving()&&!armWish&&now-(o.armAt||0)>1500){o.armAt=now;wantArm()}}
function startRoute(){
 if(path.length<2)return rmsg('Chọn ít nhất 2 ô');
 if(inCruise())return rmsg('Đang bật cruise, hãy tắt cruise trước');
 distWish=null;cruiseWish=null;
 Object.assign(route,{seg:plan().seg,i:0,cur:0,phase:'send',seq:null,busy:false});
 if(driving())route.run=true;
 else{routePending=true;route.until=performance.now()+6000;route.armAt=0;rmsg('Đang nhận quyền và ARM, lộ trình sẽ tự chạy…')}
 drawGrid();
}
function haltRoute(why,done){
 if(!route.run&&!routePending)return;
 const x=state&&state.dist;
 // Dừng bước đang chạy (lệnh hủy 0x150), trừ khi đã tới đích hoặc ECU đã tự dừng.
 if(!done&&route.run&&route.seq!==null&&x&&x.seq===route.seq&&(x.st===1||x.st===2)&&driving()&&sid)
  post('distance/cancel',{token:state.token}).then(j=>{distSeq=j.seq}).catch(()=>{});
 route.run=routePending=false;route.phase='';rmsg(why);drawGrid();
}
function routeStep(now,manual){
 if(routePending){
  if(driving()){routePending=false;route.run=true;route.phase='send'}
  else if(now>route.until){routePending=false;rmsg('Chưa ARM được: '+(state?state.message:'mất kết nối'));drawGrid()}
  else ensureArm(now,route);
 }
 if(!route.run)return;
 if(!driving())return haltRoute('Xe đã bị disarm (STOP / AEB / lỗi), lộ trình bị hủy');
 if(manual)return haltRoute('Đã hủy lộ trình vì có lệnh lái tay');
 const s=route.seg[route.i],step='Bước '+(route.i+1)+'/'+route.seg.length+': ';
 if(route.phase==='send'){
  if(route.busy)return;
  route.busy=true;route.phase='wait';route.seq=null;route.at=now;distK=kf();distSeq=-1;
  post('distance',{...segParams(s),token:state.token})
   .then(j=>{route.seq=j.seq;distSeq=j.seq})
   .catch(e=>{distSeq=null;haltRoute(step+'không gửi được lệnh: '+e.message)})
   .finally(()=>{route.busy=false});
  return rmsg(step+s.txt+' · đang gửi lệnh');
 }
 if(route.phase==='wait'){
  const x=state&&state.dist;
  if(route.seq===null||!x||x.seq!==route.seq){
   if(!route.busy&&now-route.at>3000)haltRoute(step+'ECU không xác nhận lệnh (0x151)');
   return;
  }
  if(x.st===4)return haltRoute(step+s.txt+' · dừng: '+(DCODE[x.code]||'mã '+x.code));
  if(x.st===3){
   route.phase='pause';route.at=now;route.cur=s.kind==='go'?s.at+s.n:s.at;drawGrid();
   return rmsg(step+s.txt+' · xong ('+(x.mm*kf()/10).toFixed(1)+' cm)');
  }
  const done=x.mm*kf()/10,all=x.target*kf()/10;
  if(s.kind==='go'){const c=s.at+Math.max(0,Math.min(s.n,Math.floor(done/s.cell)));if(c!==route.cur){route.cur=c;drawGrid()}}
  return rmsg(step+s.txt+' · '+done.toFixed(1)+' / '+all.toFixed(1)+' cm');
 }
 if(route.phase==='pause'&&now-route.at>=PAUSE_MS){
  if(++route.i>=route.seg.length){route.cur=path.length-1;return haltRoute('Đã tới đích ✔',true)}
  route.phase='send';
 }
}
for(let i=0;i<100;i++){const b=document.createElement('button');b.type='button';b.onclick=()=>pick(i);el('grid').append(b);cells.push(b)}
el('rUndo').onclick=()=>{path.pop();drawGrid()};el('rClear').onclick=()=>{path=[];rmsg('Chạm một ô để chọn điểm xuất phát');drawGrid()};
el('rGo').onclick=startRoute;el('rHalt').onclick=()=>haltRoute('Đã dừng lộ trình');
for(const id of ['rHead','rV','rCell','rTV','rTrack','rTK']){
 el(id).value=store.get(id,el(id).value);
 el(id).addEventListener('input',drawGrid);el(id).addEventListener('change',()=>store.set(id,el(id).value));
}

// ---------- Đi theo quãng đường: 0x150 lệnh, 0x151 trạng thái ----------
const DST=['—','Đang chạy','Đang dừng','Xong','Không chạy / đã dừng'];
const DCODE=['','ECU chưa ARM','Encoder lỗi: mất xung, hoặc 2 bánh đếm lệch nhau (nhiễu LM393), hoặc PWM tối thiểu quá thấp','Xe chưa đứng yên','Đang lái tay','STOP / AEB / lỗi an toàn','Đã hủy','Quá thời gian, bánh có quay không?','Có lệnh mới khi đang chạy','ECU không ở Manual'];
function dlabels(){el('dpmaxv').textContent=el('dpmax').value+'%';el('dpminv').textContent=el('dpmin').value+'%'}
for(const id of ['dcm','dpmax','dpmin','dlead','dk']){el(id).value=store.get(id,el(id).value);el(id).addEventListener('change',()=>{store.set(id,el(id).value);dlabels()})}
el('dpmax').oninput=el('dpmin').oninput=dlabels;
let distWish=null,distSeq=null,lastDist=null,doneSeq=null,distK=1;
const kf=()=>{const k=+el('dk').value;return k>=.5&&k<=2?k:1};
// Hệ số encoder k: quãng đường thật = k × quãng đường encoder. Gửi đích theo đơn vị encoder.
function distParams(d){
 const cm=+el('dcm').value,k=kf(),pmax=+el('dpmax').value,pmin=Math.min(+el('dpmin').value,pmax);
 const mm=Math.round(cm*10/k),lead=Math.round(Math.max(0,Math.min(10,+el('dlead').value||0))*10);
 if(!(cm>=1&&cm<=500&&mm>=10&&mm<=5000))throw Error('Quãng đường phải trong khoảng 1–500 cm');
 return {mm,d,pmax,pmin,lead};
}
function goDist(d){
 let p;try{p=distParams(d)}catch(e){el('dmsg').textContent=e.message;return}
 if(inCruise()){el('dmsg').textContent='Đang bật cruise, hãy tắt cruise trước';return}
 haltRoute('Đã hủy lộ trình để đi theo quãng đường');
 distWish={p,k:kf(),until:performance.now()+5000};
 if(!driving())wantArm();
}
function distStep(now){
 if(!distWish)return;
 if(now>distWish.until){distWish=null;el('dmsg').textContent='Chưa gửi được: '+(state?state.message:'mất kết nối');return}
 if(!driving()||busy)return;
 const p=distWish.p;distK=distWish.k;distWish=null;sendDist('distance',p);
}
// distSeq = -1 trong lúc chờ HTTP trả seq, để không hiển thị nhầm kết quả lệnh trước.
function sendDist(path,p){distSeq=-1;action(async()=>{try{const j=await post(path,{...p,token:state.token});distSeq=j.seq;return j}catch(e){distSeq=null;throw e}})}
el('dfwd').onclick=()=>goDist(1);el('drev').onclick=()=>goDist(2);
el('dcancel').onclick=()=>{distWish=null;if(driving())sendDist('distance/cancel',{})};
el('dcal').onclick=()=>{
 const real=+el('dreal').value,x=lastDist;
 if(!x||x.st!==3||x.mm<=0){el('dhint').textContent='Cần một lần chạy báo "Xong" trước khi tính hệ số.';return}
 if(!(real>0)){el('dhint').textContent='Nhập quãng đường đo bằng thước (cm).';return}
 const k=real*10/x.mm;
 if(k<.5||k>2){el('dhint').textContent='Hệ số '+k.toFixed(3)+' bất thường: kiểm tra số khe, đường kính bánh, dây encoder.';return}
 el('dk').value=k.toFixed(3);store.set('dk',el('dk').value);
 el('dhint').textContent='Đã đặt hệ số encoder = '+k.toFixed(3)+'. Chạy lại để kiểm tra.';
};
function renderDist(j){
 const x=j.dist,run=!!x&&(x.st===1||x.st===2);lastDist=x;
 const k=x&&distSeq!==null&&x.seq===distSeq?distK:kf();
 el('dfwd').disabled=el('drev').disabled=run||!!distWish||route.run||routePending||inCruise();el('dcancel').disabled=!driving();
 const bar=el('dbar');
 if(distWish){el('dmsg').textContent='Đang nhận quyền và ARM, lệnh sẽ gửi ngay sau đó…';return}
 if(distSeq===-1||(j.distPending&&(!x||x.seq!==distSeq))){el('dmsg').textContent='Đang gửi lệnh tới ECU…';return}
 if(!x){bar.style.width='0';if(distSeq!==null)el('dmsg').textContent='Chưa có 0x151 từ ECU, kiểm tra firmware Node 2';return}
 if(distSeq!==null&&x.seq!==distSeq){el('dmsg').textContent='ECU chưa xác nhận lệnh (0x151 khác seq)';return}
 const real=x.mm*k/10,tgt=x.target*k/10;
 bar.style.width=(x.target?Math.max(0,Math.min(100,x.mm/x.target*100)):0)+'%';
 bar.style.background=x.st===4?'var(--bad)':x.st===3?'var(--acc)':'var(--rev)';
 let t=DST[x.st];
 if(run)t+=' · '+real.toFixed(1)+' / '+tgt.toFixed(1)+' cm';
 else if(x.st===3){const e=real-tgt;t='Xong · đã đi '+real.toFixed(1)+' cm (đích '+tgt.toFixed(1)+' cm, lệch '+(e>=0?'+':'')+e.toFixed(1)+' cm)';
  if(doneSeq!==x.seq&&distSeq===x.seq){doneSeq=x.seq;const ee=(x.mm-x.target)/10,lead=+el('dlead').value||0;
   if(Math.abs(ee)>=.3)el('dhint').textContent='Lệch theo encoder '+(ee>=0?'+':'')+ee.toFixed(1)+' cm → thử đặt Bù trớn = '+Math.max(0,Math.min(10,lead+ee)).toFixed(1)+' cm. Nếu thước đo khác số trên, nhập số đo rồi bấm Tính hệ số.'}}
 else if(x.st===4)t=DST[4]+' · '+(DCODE[x.code]||'mã '+x.code)+(x.mm?' · đã đi '+real.toFixed(1)+' cm':'');
 el('dmsg').textContent=t;
}

// ---------- Cruise control: ECU mode 1 (0x120 / 0x130), PID encoder + bù dốc IMU ----------
let cruiseWish=null,cruiseOffAt=-1e9;
const inCruise=()=>!!state&&state.wantMode===1;
function clabels(){el('cvv').textContent=el('cv').value+' cm/s'}
el('cv').value=store.get('cv',el('cv').value);
el('cv').oninput=clabels;
el('cv').addEventListener('change',e=>{store.set('cv',el('cv').value);e.target.blur();
 if(inCruise()&&driving())action(()=>post('cruise',{on:1,v:el('cv').value,token:state.token}))});
function startCruise(){
 haltRoute('Đã hủy lộ trình để bật cruise');distWish=null;
 cruiseWish={until:performance.now()+8000,sent:false};
 el('cmsg').textContent='Đang chuyển ECU sang cruise…';
 if(!sid)doTake();
}
function stopCruise(why){
 cruiseWish=null;el('cmsg').textContent=why;
 if(sid&&state)post('cruise',{on:0,token:state.token}).catch(e=>{el('cmsg').textContent=why+' · '+e.message});
}
// Bật: nhận quyền -> /api/cruise (Gateway STOP, chuyển mode 1, gửi 0x130) -> ARM như bình thường.
function cruiseStep(now,manual){
 if(inCruise()&&driving()&&manual){
  if(now-cruiseOffAt>1000){cruiseOffAt=now;stopCruise('Đã tắt cruise vì có lệnh lái tay')}   // gửi 1 lần
  return;
 }
 if(!cruiseWish)return;
 if(now>cruiseWish.until){cruiseWish=null;el('cmsg').textContent='Chưa bật được cruise: '+(state?state.message:'mất kết nối');return}
 if(!mine()||busy)return;
 if(!cruiseWish.sent){cruiseWish.sent=true;action(()=>post('cruise',{on:1,v:el('cv').value,token:state.token}));return}
 if(!inCruise())return;
 if(driving()&&state.mode===1){cruiseWish=null;return}
 ensureArm(now,cruiseWish);
}
el('con').onclick=startCruise;el('coff').onclick=()=>stopCruise('Đã tắt cruise');
function renderCruise(j){
 const on=j.wantMode===1,run=on&&j.canDrive&&j.mode===1;
 el('con').disabled=run||!!cruiseWish;el('coff').disabled=!on&&!cruiseWish;
 el('cset').textContent=on&&j.cruise.on?j.cruise.v+' cm/s':'—';
 el('creal').textContent=j.speed===null?'—':j.speed+' cm/s';
 el('cpitch').textContent=j.pitch===null?'IMU lỗi':(j.pitch/10).toFixed(1)+'°';
 if(cruiseWish)el('cmsg').textContent='Đang chuyển ECU sang cruise… '+j.message;
 else if(run)el('cmsg').textContent='Đang giữ '+j.cruise.v+' cm/s · lái tay, Space, B hoặc STOP để tắt';
 else if(on)el('cmsg').textContent='Chờ ARM cruise: '+j.message;
}

async function poll(){
 try{const r=await fetch('/api/state',{cache:'no-store'});if(!r.ok)throw Error();render(await r.json())}
 catch{state=null;el('permit').textContent='Mất kết nối Gateway';buttons()}setTimeout(poll,200)
}
// Manual commands also refresh the lease, so skip the keepalive while driving.
async function keep(){try{if(sid&&!document.hidden&&live()&&performance.now()-sentAt>150)await post('control/keepalive')}catch(e){el('msg').textContent=e.message}setTimeout(keep,200)}
function leave(){viewEpoch++;keys.clear();pad=null;haltRoute('Rời trang, lộ trình bị hủy');if(!sid)return;const old=sid;sid='';buttons();post('control/release',{},old,true).catch(()=>{})}
document.addEventListener('visibilitychange',()=>{if(document.hidden)leave()});window.addEventListener('pagehide',leave);
labels();dlabels();clabels();drawGrid();buttons();poll();keep();setInterval(buttons,250);requestAnimationFrame(frame);
</script></html>)HTML";

class Gateway {
public:
  WebServer web{ 80 };

  void begin() {
    Serial.begin(115200);
    Serial.printf("Node1 Gateway %s, build %s %s\n", GW_FW, __DATE__, __TIME__);
    openWifi();
    token = static_cast<uint8_t>(esp_random());
    distSeq = static_cast<uint8_t>(esp_random());
    resetStop("Khởi động");
    web.collectHeaders(headers, 1);
    web.on("/", HTTP_GET, [this] {
      web.sendHeader("Cache-Control", "no-store");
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
    web.on("/api/distance", HTTP_POST, [this] {
      distanceRequest();
    });
    web.on("/api/distance/cancel", HTTP_POST, [this] {
      distanceCancel();
    });
    web.on("/api/cruise", HTTP_POST, [this] {
      cruiseRequest();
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
    uint8_t b[8]{};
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
  static constexpr uint32_t LEASE_MS = 1000, STATUS_MS = 300, TOF_MS = 300, HB_MS = 500, CMD_MS = 400;
  const char *headers[1] = { "X-SmartCar" };
  bool ap = false, installed = false, online = false, crash = false, stopAck = false;
  char sid[33]{};
  uint32_t leaseAt = 0, phaseAt = 0, neutralAt = 0, cmdAt = 0, rxCount = 0, txCount = 0;
  uint8_t token = 0, stops = 0, pwm = 0, dir = 0;
  int8_t steer = 0;
  bool modeSent = false, neutralSent = false, manualDirty = false;
  Mark stopAt, modeAt, manualAt, hbAt, installAt;
  Reading ecu, aeb, dist, hb2, hb3, hb4, odom, move, pitchR, yawR;
  // Cruise (ECU mode 1): wantMode là mode Gateway muốn ECU dùng cho lần ARM tới.
  uint8_t wantMode = 0, cruiseV = 20;
  bool cruiseOn = false, cruiseSent = false;  // cruiseSent: đã gửi 0x130 bật sau STOP gần nhất
  Mark cruiseAt;
  // 0x150 DISTANCE_CMD đang chờ ECU xác nhận bằng 0x151 cùng seq.
  uint8_t distSeq = 0, distTries = 0, distCmd[8]{};
  Mark distAt;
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

  // keepMode = true chỉ dùng khi chính Gateway STOP để vào/giữ Cruise (đổi mode, ARM lại).
  // Mọi STOP khác (nút STOP, lỗi, mất quyền) đều kết thúc Cruise và quay về Manual.
  void resetStop(const char *why, bool keepMode = false) {
    if (!keepMode) {
      wantMode = 0;
      cruiseOn = false;
    }
    cruiseSent = false;
    cruiseAt.seen = false;
    ++token;
    if (ecu.time.seen && token == ecu.b[4]) ++token;
    phase = DISARMED;
    pwm = dir = 0;
    steer = 0;
    stopAck = modeSent = neutralSent = false;
    stops = 3;
    distTries = 0;  // không gửi lại lệnh quãng đường cũ sau STOP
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

  bool sendBuf(uint16_t id, uint8_t n, const uint8_t *p) {
    twai_message_t m{};
    m.identifier = id;
    m.data_length_code = n;
    m.ss = 1;
    memcpy(m.data, p, n);
    if (twai_transmit(&m, 0) != ESP_OK) return false;
    ++txCount;
    return true;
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

  bool imuOk(uint32_t now) const {
    return pitchR.time.fresh(now, 300) && int16_t(uint16_t(pitchR.b[0] | (uint16_t(pitchR.b[1]) << 8))) != -32768;
  }
  const char *armBlock(uint32_t now) const {
    if (!online) return "CAN offline";
    if (!leased(now)) return "Chưa có quyền điều khiển";
    if (phase == DRIVING) return "Đã ARM";
    if (phase != DISARMED) return "Đang chờ ECU xác nhận ARM";
    if (!ecu.time.fresh(now, STATUS_MS)) return "Chờ trạng thái ECU 0x210";
    if (const char *why = sensorBlock(now)) return why;
    // Cruise cần IMU: ECU ở mode 1 mà thiếu IMU sẽ đứng ở FAILSAFE, nên báo lý do này trước.
    if (wantMode == 1 && !cruiseOn) return "Bấm Bật cruise";
    if (wantMode == 1 && !imuOk(now)) return "Chờ IMU Node 4 hợp lệ (0x300)";
    if (ecu.b[1] != 1 || (ecu.b[3] & 1)) return "Chờ ECU về IDLE và DISARMED";
    if (wantMode == 1) {
      if (ecu.b[0] != 1 || !modeSent) return "Chờ ECU vào Cruise (mode 1)";
      if (!cruiseSent) return "Chờ gửi tốc độ cruise (0x130)";
    } else if (ecu.b[0] != 0 || !modeSent) {
      return "Chờ ECU xác nhận Manual";
    }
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
      if (phase != DRIVING && now - phaseAt > 1000) {
        resetStop("ARM hết hạn, đã yêu cầu STOP");
      } else if (phase == DRIVING && (pwm || dir) && int32_t(now - cmdAt) > int32_t(CMD_MS)) {
        // Continuous web control: a stalled browser or gamepad must not keep
        // the last speed. Go to neutral but stay ARMed.
        pwm = dir = 0;
        steer = 0;
        manualDirty = true;
        event = "Mất lệnh lái liên tục từ web, đã về 0";
      }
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
      case 0x703: {
        // Node 4 is optional, but once seen a malformed heartbeat counts as a fault.
        const uint8_t bad = 2;
        if (n == 1) hb4.set(d, n, now);
        else hb4.set(&bad, 1, now);
        break;
      }
      case 0x300:
        if (n == 2) pitchR.set(d, n, now);
        break;
      case 0x310:
        if (n == 2) yawR.set(d, n, now);
        break;
      case 0x151:
        if (n == 7 && d[1] <= 4 && d[2] <= 9) {
          move.set(d, n, now);
          if (distTries && d[0] == distSeq) distTries = 0;  // ECU đã nhận lệnh
        } else {
          move.time.seen = false;
        }
        break;
      case 0x210:
        if (n != 5 || d[0] > 2 || d[1] > 5 || d[2] > 11 || d[3] > 15) {
          ecu.time.seen = false;
          break;
        }
        ecu.set(d, n, now);
        if (phase == DRIVING && (!(d[3] & 1) || d[4] != token || d[0] != wantMode || d[1] >= 3)) {
          resetStop("ECU đã disarm hoặc đổi phiên");
        } else if (phase == AWAIT_ARM && d[4] == token && (d[3] & 1) && d[0] == wantMode && d[1] <= 2) {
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
    if (stopAck && (!modeSent || (ecu.b[0] != wantMode && !modeAt.fresh(now, 99)))) {
      if (send(0x120, 2, wantMode, 0)) {
        modeSent = true;
        modeAt.set(now);
      }
      return;
    }
    // Cruise: 0x130 mỗi 100 ms (ECU chỉ nhận khi đã ở mode 1; STOP mới xóa cruise_on trong ECU,
    // nên ARM chỉ được gửi sau khi đã có một 0x130 bật đến sau STOP đó).
    if (wantMode == 1 && stopAck && modeSent && !cruiseAt.fresh(now, 99)) {
      if (send(0x130, 2, cruiseV, cruiseOn ? 1 : 0)) {
        cruiseAt.set(now);
        if (cruiseOn && ecu.b[0] == 1) cruiseSent = true;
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
    if (distTries && phase == DRIVING && !distAt.fresh(now, 49)) {
      if (sendBuf(0x150, 8, distCmd)) {
        distAt.set(now);
        if (!--distTries) event = "ECU chưa xác nhận lệnh quãng đường (0x151)";
      }
      return;
    }
    if (phase == PREPARING && !stops && stopAck && neutralSent && now - neutralAt >= 20 && modeSent && ecu.b[0] == wantMode && (wantMode == 0 || cruiseSent) && ecu.b[1] == 1 && !(ecu.b[3] & 1) && ecu.b[4] == token) {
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
    resetStop("Đang xác nhận STOP trước ARM", true);
    phase = PREPARING;
    phaseAt = millis();
    ok(202, "Đã yêu cầu ARM, chờ phản hồi 0x210");
  }
  void manualRequest() {
    if (!authorize() || !matchingToken()) return;
    if (wantMode != 0) {
      error(409, "Đang bật Cruise, hãy tắt cruise trước");
      return;
    }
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
    cmdAt = leaseAt = millis();  // a drive command also proves the page is alive
    ok(200, "Đã nhận lệnh Manual");
  }
  void queueDistance(const uint8_t *c) {
    memcpy(distCmd, c, 8);
    distTries = 5;
    distAt.seen = false;
    leaseAt = millis();
  }
  void distanceRequest() {
    if (!authorize() || !matchingToken()) return;
    if (wantMode != 0) {
      error(409, "Đang bật Cruise, hãy tắt cruise trước");
      return;
    }
    if (phase != DRIVING) {
      error(409, "Chờ ECU xác nhận ARM");
      return;
    }
    int mm, d, pmax, pmin, lead;
    if (!number("mm", 10, 5000, mm) || !number("d", 1, 4, d) || !number("pmax", 1, 100, pmax) ||
        !number("pmin", 0, 100, pmin) || pmin > pmax || !number("lead", 0, 100, lead)) {
      error(400, "Quãng đường 10–5000 mm, hướng 1–4, PWM 1–100, PWM min ≤ max, bù trớn 0–100 mm");
      return;
    }
    const uint8_t c[8] = { ++distSeq, uint8_t(mm & 255), uint8_t(mm >> 8), uint8_t(d),
                           uint8_t(pmax), uint8_t(pmin), uint8_t(lead), 0 };
    queueDistance(c);
    static const char *const what[] = { "", "Đã gửi lệnh tiến theo quãng đường", "Đã gửi lệnh lùi theo quãng đường",
                                         "Đã gửi lệnh quay trái tại chỗ", "Đã gửi lệnh quay phải tại chỗ" };
    event = what[d];
    json(202, String("{\"note\":\"") + event + "\",\"seq\":" + String(distSeq) + "}");
  }
  void distanceCancel() {
    if (!authorize() || !matchingToken()) return;
    if (phase != DRIVING) {
      error(409, "Xe chưa ARM, không có gì để hủy");
      return;
    }
    const uint8_t c[8] = { ++distSeq, 0, 0, 0, 0, 0, 0, 0 };
    queueDistance(c);
    event = "Đã gửi lệnh hủy quãng đường";
    json(202, String("{\"note\":\"") + event + "\",\"seq\":" + String(distSeq) + "}");
  }
  void cruiseRequest() {
    if (!authorize() || !matchingToken()) return;
    int on, v = cruiseV;
    if (!number("on", 0, 1, on) || (on && !number("v", 5, 60, v))) {
      error(400, "on 0/1, tốc độ 5–60 cm/s");
      return;
    }
    leaseAt = millis();
    if (!on) {
      resetStop("Đã tắt cruise");  // STOP: ECU disarm, lần ARM sau quay về Manual
      ok(202, "Đã tắt cruise, xe dừng");
      return;
    }
    cruiseV = uint8_t(v);
    if (wantMode == 1 && cruiseOn) {  // đang cruise: chỉ đổi tốc độ, 0x130 gửi lại ngay
      cruiseAt.seen = false;
      event = "Đã đổi tốc độ cruise";
      ok(200, "Đã đổi tốc độ cruise");
      return;
    }
    // ECU chỉ đổi mode khi DISARM: STOP trước, chọn mode 1, gửi 0x130, rồi chờ trang web ARM.
    resetStop("Chuyển sang Cruise (mode 1)", true);
    wantMode = 1;
    cruiseOn = true;
    ok(202, "Đang chuyển sang Cruise, chờ ARM");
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
    j.reserve(1100);
    j = String("{\"fw\":\"") + GW_FW + " · build " + __DATE__ + " " + __TIME__ + "\",\"lease\":" + (leased(now) ? "true" : "false") + ",\"can\":" + (online ? "true" : "false");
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
    j += String(",\"hb4\":") + value(hb4.time.fresh(now, HB_MS), hb4.b[0]);
    bool imu = imuOk(now), yawOk = yawR.time.fresh(now, 300);
    int16_t pitch = int16_t(uint16_t(pitchR.b[0] | (uint16_t(pitchR.b[1]) << 8)));
    int16_t yaw = int16_t(uint16_t(yawR.b[0] | (uint16_t(yawR.b[1]) << 8)));
    j += String(",\"mode\":") + value(known, ecu.b[0]) + ",\"wantMode\":" + String(wantMode);
    j += String(",\"cruise\":{\"v\":") + String(cruiseV) + ",\"on\":" + (cruiseOn ? "true" : "false") + "}";
    j += String(",\"pitch\":") + value(imu, pitch) + ",\"yaw\":" + value(yawOk && yaw != -32768, yaw);
    j += String(",\"distPending\":") + (distTries ? "true" : "false") + ",\"dist\":";
    if (move.time.fresh(now, 500)) {
      int16_t mm = int16_t(uint16_t(move.b[3] | (uint16_t(move.b[4]) << 8)));
      uint16_t target = move.b[5] | (uint16_t(move.b[6]) << 8);
      j += String("{\"seq\":") + String(move.b[0]) + ",\"st\":" + String(move.b[1]) + ",\"code\":" + String(move.b[2]) +
           ",\"mm\":" + String(mm) + ",\"target\":" + String(target) + "}";
    } else {
      j += "null";
    }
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
