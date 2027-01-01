/*
 * Spherical Bot ("SphereBot") — ESP32 Controller, NVS Tuning, Standby/Deep Sleep & Web OTA
 *
 * Hardware:
 *   - ESP32 DevKit V1 (3.3 V logic, LM2596 5.05 V buck at VIN)
 *   - TB6612FNG Dual H-Bridge (SparkFun_TB6612.h) driving 2 parallel 12 V 150 RPM axle motors
 *   - MG995 Pendulum Steering Servo (ESP32Servo.h, 50 Hz, 500-2500 us) on GPIO 18
 *   - Optional magnetic reed wake switch on GPIO 34 (active HIGH, external 10k pull-down)
 */

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Update.h>
#include <Preferences.h>
#include <SparkFun_TB6612.h>
#include <ESP32Servo.h>
#include "driver/gpio.h"
#include "esp_sleep.h"

#include <cstdlib>
#include <cstring>
#include <strings.h>

// ============================================================================
// 1. HARDWARE & TUNABLE CONFIGURATION
// ============================================================================

constexpr uint8_t AIN1_PIN = 27;
constexpr uint8_t AIN2_PIN = 26;
constexpr uint8_t PWMA_PIN = 25;

constexpr uint8_t BIN1_PIN = 33;
constexpr uint8_t BIN2_PIN = 32;
constexpr uint8_t PWMB_PIN = 13;

constexpr uint8_t STBY_PIN = 14;

// Motor polarity offsets (1 or -1).
// Swapped Motor A to -1 so both left and right motors drive forward together.
const int offsetA = -1;
const int offsetB = -1;

// Pendulum Steering Servo (MG995)
constexpr uint8_t SERVO_PIN    = 18;
constexpr int     SERVO_MIN_US = 500;
constexpr int     SERVO_MAX_US = 2500;
constexpr uint8_t SERVO_CENTER = 90;

// NVS Persisted Defaults & Allowed Bounds
constexpr char    NVS_NS[]         = "botcfg";
constexpr uint8_t DEFAULT_TILT_DEG = 35;
constexpr uint8_t MIN_TILT_DEG     = 5;
constexpr uint8_t MAX_TILT_DEG     = 65;

constexpr uint8_t DEFAULT_MAX_PWM  = 60;
constexpr uint8_t MIN_MAX_PWM      = 30;
constexpr uint8_t MAX_MAX_PWM      = 255;

// Motor Ramping & Safety Timings
constexpr int16_t  RAMP_STEP              = 10;
constexpr uint32_t CONTROL_TICK_MS        = 20;
constexpr uint32_t WS_WATCHDOG_MS         = 350;
constexpr uint32_t SERVO_DETACH_DELAY_MS  = 250;
constexpr uint64_t DEEP_SLEEP_TIMER_US    = 60ULL * 1000000ULL;
constexpr uint32_t TIMER_WAKE_WINDOW_MS   = 12000UL;
constexpr uint32_t AUTO_DEEPSLEEP_IDLE_MS = 10UL * 60UL * 1000UL;
constexpr gpio_num_t REED_WAKE_GPIO       = GPIO_NUM_34;

// Wi-Fi SoftAP
const char*       AP_SSID    = "SphereBot";
// Private access point. Generate a fresh key on each boot unless configured locally.
#if __has_include("secrets.h")
#include "secrets.h"
static_assert(sizeof(AP_PASS) >= 13 && sizeof(AP_PASS) <= 64, "Use 12-63 characters");
#else
#define TEMPORARY_AP_KEY
char AP_PASS[25];
#endif
constexpr uint8_t AP_CHANNEL = 6;

const IPAddress AP_IP(192, 168, 4, 1);
const IPAddress AP_GW(192, 168, 4, 1);
const IPAddress AP_MASK(255, 255, 255, 0);

// ============================================================================
// 2. GLOBAL OBJECTS & RUNTIME STATE
// ============================================================================

Motor motorA(AIN1_PIN, AIN2_PIN, PWMA_PIN, offsetA, STBY_PIN);
Motor motorB(BIN1_PIN, BIN2_PIN, PWMB_PIN, offsetB, STBY_PIN);
Servo pendulumServo;
Preferences prefs;

WebServer server(80);
WebSocketsServer webSocket(81);

uint8_t tiltDeg    = DEFAULT_TILT_DEG;
uint8_t maxPwm     = DEFAULT_MAX_PWM;
uint8_t servoLeft  = SERVO_CENTER - DEFAULT_TILT_DEG;
uint8_t servoRight = SERVO_CENTER + DEFAULT_TILT_DEG;

int16_t currentPwm        = 0;
int16_t targetPwm         = 0;
uint8_t currentServoAngle = SERVO_CENTER;
uint8_t targetServoAngle  = SERVO_CENTER;

uint32_t bootMs               = 0;
uint32_t lastWsPacketMs       = 0;
uint32_t lastControlTickMs    = 0;
uint32_t lastActivityMs       = 0;
uint32_t standbyDetachAtMs    = 0;
uint32_t rebootAtMs           = 0;
bool     failsafeTripped      = true;
bool     standbyMode          = false;
bool     standbyDetachPending = false;
bool     timerWakePending     = false;
bool     clientSeenSinceBoot  = false;
bool     otaActive            = false;
bool     rebootScheduled      = false;
bool     deepSleepScheduled   = false;

char    serialBuf[40];
uint8_t serialIdx = 0;

// ============================================================================
// 3. PROGMEM WEB ASSETS
// ============================================================================

const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<title>SphereBot</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent;user-select:none;-webkit-user-select:none}
html,body{margin:0;padding:0;width:100%;height:100dvh;overflow:hidden;background:#0b0f14;color:#e6edf3;font-family:system-ui,-apple-system,sans-serif;touch-action:none}
body{display:flex;flex-direction:column}
header{display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:6px;padding:8px 10px;background:#111822;border-bottom:1px solid #1f2a37;flex-shrink:0}
.grp{display:flex;align-items:center;gap:6px}
.st{display:flex;align-items:center;gap:6px;font-size:11px;font-weight:700;letter-spacing:.04em;padding:5px 9px;border-radius:999px;background:#2a1215;color:#ff6b6b;border:1px solid #5c1d24}
.st.ok{background:#0f291e;color:#3fb950;border-color:#1f5c3a}
.st.sb{background:#2b210e;color:#f0b429;border-color:#614714}
.dot{width:7px;height:7px;border-radius:50%;background:currentColor}
.estop{background:#d92d20;color:#fff;border:2px solid #ff6b6b;border-radius:10px;padding:7px 14px;font-size:13px;font-weight:800;letter-spacing:.05em;cursor:pointer;touch-action:none}
.estop:active{background:#912018;transform:scale(.96)}
.chip{color:#c9d6e3;font-size:11px;font-weight:700;text-decoration:none;padding:6px 9px;border:1px solid #2b3a4d;border-radius:8px;background:#16202c;cursor:pointer}
.chip.act{background:#614714;border-color:#f0b429;color:#ffe58f}
.chip.ds{border-color:#612228;color:#ff9b9b}
.chip.ota{color:#7cc4ff}
#cfg{display:none;grid-template-columns:1fr 1fr;gap:10px;padding:8px 12px;background:#0f1620;border-bottom:1px solid #1f2a37;flex-shrink:0}
#cfg.open{display:grid}
.cbox{display:flex;align-items:center;gap:8px;font-size:12px;font-weight:600}
.cbox label{white-space:nowrap;color:#9fb0c3}
.cbox input[type=range]{flex:1;min-width:60px;accent-color:#155eef;touch-action:pan-x}
.cbox input[type=number]{width:56px;padding:4px 5px;background:#0b0f14;color:#e6edf3;border:1px solid #2b3a4d;border-radius:6px;font-size:12px;font-weight:700;text-align:center}
main{flex:1;display:grid;grid-template-columns:1fr 1fr;gap:12px;padding:12px;min-height:0}
.pad{display:flex;align-items:center;justify-content:center;gap:12px;background:#10161f;border:1px solid #1d2735;border-radius:18px;padding:12px}
.drv{flex-direction:column}
.str{flex-direction:column;justify-content:center}
.btn{flex:1;width:100%;height:100%;min-height:72px;max-height:220px;border:2px solid #2b3a4d;border-radius:16px;background:#17212e;color:#dce6f2;font-size:clamp(15px,3vw,23px);font-weight:800;letter-spacing:.04em;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:4px;touch-action:none;cursor:pointer;transition:background .06s,border-color .06s,transform .06s}
.btn span{font-size:clamp(20px,4.2vw,32px);line-height:1}
.btn.on{background:#155eef;border-color:#84adff;color:#fff;transform:scale(.97);box-shadow:0 0 18px rgba(21,94,239,.45)}
.sinfo{display:flex;justify-content:space-between;width:100%;font-size:12px;font-weight:700;color:#9fb0c3}
.sval{color:#7cc4ff;font-size:clamp(18px,3.2vw,26px);font-weight:800}
.swrap{width:100%;padding:14px 6px}
#steer{-webkit-appearance:none;appearance:none;width:100%;height:46px;border-radius:999px;background:linear-gradient(90deg,#17212e 0%,#26384d 50%,#17212e 100%);border:2px solid #2b3a4d;outline:none;touch-action:none;cursor:pointer}
#steer::-webkit-slider-thumb{-webkit-appearance:none;appearance:none;width:54px;height:54px;border-radius:50%;background:#155eef;border:3px solid #84adff;box-shadow:0 0 14px rgba(21,94,239,.6)}
#steer::-moz-range-thumb{width:54px;height:54px;border-radius:50%;background:#155eef;border:3px solid #84adff;box-shadow:0 0 14px rgba(21,94,239,.6)}
@media(orientation:portrait){
  #cfg{grid-template-columns:1fr}
  main{gap:10px;padding:10px}
  .pad{padding:10px;gap:10px}
}
</style>
</head>
<body>
<header>
  <div class="grp">
    <div id="st" class="st"><i class="dot"></i><b id="stx">DISCONNECTED</b></div>
    <button id="tbtn" class="chip" type="button">TUNE &#9662;</button>
  </div>
  <button id="x" class="estop" type="button">E-STOP</button>
  <div class="grp">
    <button id="sb" class="chip" type="button">STANDBY</button>
    <button id="ds" class="chip ds" type="button">DEEP SLEEP</button>

  </div>
</header>
<section id="cfg">
  <div class="cbox">
    <label for="ar">Limit &plusmn;&deg;</label>
    <input id="ar" type="range" min="5" max="65" value="35">
    <input id="an" type="number" min="5" max="65" value="35">
  </div>
  <div class="cbox">
    <label for="pr">Speed</label>
    <input id="pr" type="range" min="30" max="255" value="60">
    <input id="pn" type="number" min="30" max="255" value="60">
  </div>
</section>
<main>
  <section class="pad drv">
    <button class="btn" data-d="1" id="bF" type="button"><span>&#9650;</span>FORWARD</button>
    <button class="btn" data-d="-1" id="bB" type="button"><span>&#9660;</span>BACKWARD</button>
  </section>
  <section class="pad str">
    <div class="sval" id="sang">90&deg;</div>
    <div class="swrap"><input id="steer" type="range" min="55" max="125" value="90"></div>
    <div class="sinfo"><span id="smin">L 55&deg;</span><span>90&deg;</span><span id="smax">R 125&deg;</span></div>
  </section>
</main>
<script>
(()=>{
const $=id=>document.getElementById(id),ptrs=new Map(),dkeys=new Set(),skeys=new Set();
const st=$('st'),stx=$('stx'),estop=$('x'),sb=$('sb'),ds=$('ds'),cfg=$('cfg'),tbtn=$('tbtn');
const ar=$('ar'),an=$('an'),pr=$('pr'),pn=$('pn'),steer=$('steer'),sang=$('sang'),smin=$('smin'),smax=$('smax');
const bF=$('bF'),bB=$('bB');
let ws=null,tilt=35,steerVal=90,lastFrame='G0,90',estopHit=false,inStandby=false;

function driveDir(){
  let f=dkeys.has(1),b=dkeys.has(-1);
  for(const v of ptrs.values()){if(v===1)f=1;else if(v===-1)b=1;}
  bF.classList.toggle('on',!!f);
  bB.classList.toggle('on',!!b);
  return (f&&!b)?1:(b&&!f)?-1:0;
}
function clampAngle(v){return Math.max(90-tilt,Math.min(90+tilt,v));}
function applySliderBounds(){
  const mn=90-tilt,mx=90+tilt;
  steer.min=mn;steer.max=mx;
  smin.textContent='L '+mn+'\u00b0';
  smax.textContent='R '+mx+'\u00b0';
  steerVal=clampAngle(steerVal);
  steer.value=steerVal;
  sang.textContent=steerVal+'\u00b0';
}
function frame(){return 'G'+driveDir()+','+clampAngle(steerVal);}
function tx(c){if(ws&&ws.readyState===1)ws.send(c);}
function sync(force){
  const f=frame();
  if(f!=='G0,90')estopHit=false;
  if(force||f!==lastFrame){lastFrame=f;if(!estopHit&&!inStandby)tx(f);}
}
function centerSteer(){steerVal=90;steer.value=90;sang.textContent='90\u00b0';}
function triggerEstop(){
  estopHit=true;ptrs.clear();dkeys.clear();skeys.clear();centerSteer();driveDir();lastFrame='G0,90';tx('X');
}
function setStandbyUI(s){
  inStandby=!!s;
  sb.textContent=inStandby?'WAKE':'STANDBY';
  sb.classList.toggle('act',inStandby);
  st.classList.toggle('sb',inStandby&&ws&&ws.readyState===1);
  if(ws&&ws.readyState===1)stx.textContent=inStandby?'STANDBY':'CONNECTED';
  if(inStandby){ptrs.clear();dkeys.clear();skeys.clear();centerSteer();driveDir();lastFrame='G0,90';}
}

for(const el of [bF,bB]){
  const d=parseInt(el.dataset.d,10);
  el.addEventListener('pointerdown',e=>{
    e.preventDefault();
    try{el.setPointerCapture(e.pointerId);}catch(_){}
    ptrs.set(e.pointerId,d);sync(true);
  });
  const rel=e=>{if(ptrs.delete(e.pointerId))sync(true);};
  el.addEventListener('pointerup',rel);
  el.addEventListener('pointercancel',rel);
  el.addEventListener('lostpointercapture',rel);
}

steer.addEventListener('input',()=>{
  steerVal=clampAngle(parseInt(steer.value,10)||90);
  sang.textContent=steerVal+'\u00b0';
  sync(true);
});
const relSteer=()=>{if(steerVal!==90){centerSteer();sync(true);}};
steer.addEventListener('pointerup',relSteer);
steer.addEventListener('pointercancel',relSteer);
steer.addEventListener('change',relSteer);

estop.addEventListener('pointerdown',e=>{e.preventDefault();triggerEstop();});
tbtn.onclick=()=>cfg.classList.toggle('open');
sb.onclick=()=>tx(inStandby?'WAKE':'SLEEP');
ds.onclick=()=>{
  if(confirm('Enter Deep Sleep? Motors off, STBY latched LOW. Wakes every 60s (12s window) or via GPIO34 reed switch.')){
    ptrs.clear();dkeys.clear();skeys.clear();centerSteer();driveDir();tx('DEEPSLEEP');
  }
};

function bindCfg(rng,num,min,max,pfx,isTilt){
  const send=v=>{
    const n=Math.max(min,Math.min(max,parseInt(v,10)||min));
    rng.value=n;num.value=n;
    if(isTilt){tilt=n;applySliderBounds();}
    tx(pfx+n);
  };
  rng.oninput=()=>{
    const n=parseInt(rng.value,10);
    num.value=n;
    if(isTilt){tilt=n;applySliderBounds();}
    tx(pfx+n);
  };
  num.onchange=()=>send(num.value);
}
bindCfg(ar,an,5,65,'A:',true);
bindCfg(pr,pn,30,255,'P:',false);

function updateKeySteer(){
  const l=skeys.has('L'),r=skeys.has('R');
  steerVal=(l&&!r)?(90-tilt):(r&&!l)?(90+tilt):90;
  steer.value=steerVal;sang.textContent=steerVal+'\u00b0';
  sync(true);
}
addEventListener('keydown',e=>{
  if(['INPUT','TEXTAREA'].includes(e.target.tagName)&&e.target!==steer)return;
  if(e.code==='Space'){e.preventDefault();if(!e.repeat)triggerEstop();return;}
  if(e.repeat)return;
  if(e.code==='KeyW'||e.code==='ArrowUp'){e.preventDefault();dkeys.add(1);sync(true);}
  else if(e.code==='KeyS'||e.code==='ArrowDown'){e.preventDefault();dkeys.add(-1);sync(true);}
  else if(e.code==='KeyA'||e.code==='ArrowLeft'){e.preventDefault();skeys.add('L');updateKeySteer();}
  else if(e.code==='KeyD'||e.code==='ArrowRight'){e.preventDefault();skeys.add('R');updateKeySteer();}
});
addEventListener('keyup',e=>{
  if(e.code==='KeyW'||e.code==='ArrowUp'){if(dkeys.delete(1))sync(true);}
  else if(e.code==='KeyS'||e.code==='ArrowDown'){if(dkeys.delete(-1))sync(true);}
  else if(e.code==='KeyA'||e.code==='ArrowLeft'){if(skeys.delete('L'))updateKeySteer();}
  else if(e.code==='KeyD'||e.code==='ArrowRight'){if(skeys.delete('R'))updateKeySteer();}
});

function clearAll(){
  if(ptrs.size||dkeys.size||skeys.size||steerVal!==90){
    ptrs.clear();dkeys.clear();skeys.clear();centerSteer();sync(true);
  }
}
addEventListener('blur',clearAll);
document.addEventListener('visibilitychange',()=>{if(document.hidden)clearAll();});

function connect(){
  ws=new WebSocket('ws://'+location.hostname+':81/');
  ws.onopen=()=>{st.classList.add('ok');stx.textContent=inStandby?'STANDBY':'CONNECTED';tx('S');};
  ws.onmessage=ev=>{
    if(typeof ev.data==='string'&&ev.data.startsWith('CFG:')){
      const p=ev.data.slice(4).split(',');
      if(p.length>=3){
        tilt=parseInt(p[0],10)||35;
        ar.value=an.value=tilt;
        pr.value=pn.value=p[1];
        applySliderBounds();
        setStandbyUI(p[2]==='1');
      }
    }
  };
  const down=()=>{st.classList.remove('ok','sb');stx.textContent='DISCONNECTED';setTimeout(connect,1000);};
  ws.onclose=down;
  ws.onerror=()=>{try{ws.close();}catch(_){}};
}
connect();

setInterval(()=>{if(!estopHit&&!inStandby&&lastFrame!=='G0,90')tx(lastFrame);},50);
})();
</script>
</body>
</html>)rawliteral";

const char UPDATE_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SphereBot OTA Update</title>
<style>
body{margin:0;padding:24px;background:#0b0f14;color:#e6edf3;font-family:system-ui,-apple-system,sans-serif;display:flex;justify-content:center}
.card{width:100%;max-width:420px;background:#111822;border:1px solid #1f2a37;border-radius:14px;padding:20px}
h1{margin:0 0 8px;font-size:20px}
p{margin:0 0 16px;color:#9fb0c3;font-size:14px;line-height:1.4}
input[type=file]{width:100%;margin-bottom:14px;padding:10px;background:#0b0f14;border:1px solid #2b3a4d;border-radius:8px;color:#e6edf3}
button{width:100%;padding:12px;background:#155eef;color:#fff;border:0;border-radius:10px;font-size:15px;font-weight:700;cursor:pointer}
button:disabled{opacity:.5;cursor:not-allowed}
.bar{margin-top:14px;height:12px;background:#0b0f14;border:1px solid #263547;border-radius:999px;overflow:hidden}
#fill{height:100%;width:0;background:#3fb950;transition:width .1s}
#msg{margin-top:10px;font-size:13px;color:#9fb0c3;min-height:18px}
a{display:inline-block;margin-top:16px;color:#7cc4ff;font-size:13px;text-decoration:none}
</style>
</head>
<body>
<div class="card">
  <h1>Wireless Firmware Update</h1>
  <p>Select compiled <code>.bin</code> firmware. Motors are braked, STBY is pulled LOW, and the servo is detached before flashing.</p>
  <form id="fm">
    <input id="f" type="file" name="update" accept=".bin" required>
    <button id="b" type="submit">Upload &amp; Flash</button>
  </form>
  <div class="bar"><div id="fill"></div></div>
  <div id="msg">Ready.</div>
  <a href="/">&larr; Back to Controller</a>
</div>
<script>
const fm=document.getElementById('fm'),f=document.getElementById('f'),b=document.getElementById('b'),fill=document.getElementById('fill'),msg=document.getElementById('msg');
fm.onsubmit=e=>{
  e.preventDefault();
  if(!f.files.length)return;
  b.disabled=true;
  fill.style.width='0%';
  msg.textContent='Uploading... 0%';
  const fd=new FormData();
  fd.append('update',f.files[0]);
  const x=new XMLHttpRequest();
  x.open('POST','/update');
  x.upload.onprogress=ev=>{
    if(ev.lengthComputable){
      const p=Math.round((ev.loaded/ev.total)*100);
      fill.style.width=p+'%';
      msg.textContent=p<100?'Uploading... '+p+'%':'Writing flash & verifying...';
    }
  };
  x.onload=()=>{
    if(x.status===200&&x.responseText==='OK'){
      fill.style.width='100%';
      msg.textContent='Flash complete! Rebooting ESP32... returning in 7s.';
      setTimeout(()=>{location.href='/';},7000);
    }else{
      msg.textContent='Update failed: '+x.responseText;
      b.disabled=false;
    }
  };
  x.onerror=()=>{msg.textContent='Connection lost during upload.';b.disabled=false;};
  x.send(fd);
};
</script>
</body>
</html>)rawliteral";

// ============================================================================
// 4. CONFIGURATION & NVS PERSISTENCE
// ============================================================================

inline void updateServoBounds() {
  servoLeft  = SERVO_CENTER - tiltDeg;
  servoRight = SERVO_CENTER + tiltDeg;
}

inline uint8_t clampServoToLimit(int angle) {
  return static_cast<uint8_t>(constrain(angle, static_cast<int>(servoLeft), static_cast<int>(servoRight)));
}

void sendConfig(int clientNum = -1) {
  char buf[24];
  snprintf(buf, sizeof(buf), "CFG:%u,%u,%u", tiltDeg, maxPwm, standbyMode ? 1U : 0U);
  if (clientNum < 0) {
    webSocket.broadcastTXT(buf);
  } else {
    webSocket.sendTXT(static_cast<uint8_t>(clientNum), buf);
  }
}

void loadConfig() {
  prefs.begin(NVS_NS, false);
  tiltDeg = constrain(prefs.getUChar("tiltDeg", DEFAULT_TILT_DEG), MIN_TILT_DEG, MAX_TILT_DEG);
  maxPwm  = constrain(prefs.getUChar("maxPwm", DEFAULT_MAX_PWM), MIN_MAX_PWM, MAX_MAX_PWM);
  updateServoBounds();
}

void setTiltDeg(int val) {
  const uint8_t clamped = static_cast<uint8_t>(constrain(val, MIN_TILT_DEG, MAX_TILT_DEG));
  if (clamped != tiltDeg) {
    tiltDeg = clamped;
    prefs.putUChar("tiltDeg", tiltDeg);
    updateServoBounds();
    targetServoAngle = clampServoToLimit(targetServoAngle);
  }
  sendConfig();
  Serial.printf("[CFG] tiltDeg=%u (limit %u..%u)\n", tiltDeg, servoLeft, servoRight);
}

void setMaxPwm(int val) {
  const uint8_t clamped = static_cast<uint8_t>(constrain(val, MIN_MAX_PWM, MAX_MAX_PWM));
  if (clamped != maxPwm) {
    maxPwm = clamped;
    prefs.putUChar("maxPwm", maxPwm);
    if (targetPwm > 0) targetPwm = maxPwm;
    else if (targetPwm < 0) targetPwm = -static_cast<int16_t>(maxPwm);
    currentPwm = constrain(currentPwm, -static_cast<int16_t>(maxPwm), static_cast<int16_t>(maxPwm));
  }
  sendConfig();
  Serial.printf("[CFG] maxPwm=%u\n", maxPwm);
}

// ============================================================================
// 5. ACTUATORS, STANDBY, DEEP SLEEP & OTA INTERLOCK
// ============================================================================

void attachServoCentered() {
  if (!pendulumServo.attached()) {
    pendulumServo.setPeriodHertz(50);
    pendulumServo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
  }
  pendulumServo.write(SERVO_CENTER);
  currentServoAngle = SERVO_CENTER;
  targetServoAngle  = SERVO_CENTER;
}

void haltActuators(bool detachServo) {
  brake(motorA, motorB);
  digitalWrite(STBY_PIN, LOW);
  currentPwm       = 0;
  targetPwm        = 0;
  targetServoAngle = SERVO_CENTER;

  if (pendulumServo.attached()) {
    if (currentServoAngle != SERVO_CENTER) {
      pendulumServo.write(SERVO_CENTER);
      currentServoAngle = SERVO_CENTER;
      if (detachServo) delay(SERVO_DETACH_DELAY_MS);
    }
    if (detachServo) pendulumServo.detach();
  }
  failsafeTripped = true;
}

void enterStandbyMode() {
  if (standbyMode || otaActive) return;
  standbyMode = true;
  haltActuators(false);

  if (pendulumServo.attached()) {
    standbyDetachPending = true;
    standbyDetachAtMs    = millis() + SERVO_DETACH_DELAY_MS;
  } else {
    setCpuFrequencyMhz(80);
    WiFi.setSleep(true);
  }
  sendConfig();
  Serial.println("[PWR] STANDBY requested...");
}

void exitStandbyMode() {
  if (!standbyMode || otaActive) return;
  standbyMode          = false;
  standbyDetachPending = false;
  setCpuFrequencyMhz(240);
  WiFi.setSleep(false);
  attachServoCentered();
  lastWsPacketMs  = millis();
  failsafeTripped = true;
  sendConfig();
  Serial.println("[PWR] WAKE (240 MHz, servo attached)");
}

void enterDeepSleep(const char* reason) {
  Serial.printf("[PWR] Deep Sleep (%s)\n", reason);
  haltActuators(true);
  Serial.flush();

  prefs.end();
  webSocket.disconnect();
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);

  pinMode(STBY_PIN, OUTPUT);
  digitalWrite(STBY_PIN, LOW);
  gpio_hold_en(static_cast<gpio_num_t>(STBY_PIN));
  gpio_deep_sleep_hold_en();

  esp_sleep_enable_timer_wakeup(DEEP_SLEEP_TIMER_US);
  esp_sleep_enable_ext0_wakeup(REED_WAKE_GPIO, 1);
  esp_deep_sleep_start();
}

void enterOtaSafeMode() {
  if (otaActive) return;
  otaActive            = true;
  standbyDetachPending = false;
  haltActuators(true);
  Serial.println("[OTA] Safe mode active");
}

// ============================================================================
// 6. WEBSOCKET COMMAND PARSER (ZERO DYNAMIC ALLOCATION)
// ============================================================================

bool parseIntRange(const uint8_t* p, size_t len, size_t idx, size_t endIdx, int& outVal) {
  if (idx >= endIdx || endIdx > len) return false;
  bool neg = false;
  if (p[idx] == '-') {
    neg = true;
    if (++idx >= endIdx) return false;
  }
  int acc = 0;
  for (size_t i = idx; i < endIdx; ++i) {
    if (p[i] < '0' || p[i] > '9') return false;
    acc = acc * 10 + (p[i] - '0');
    if (acc > 1000) return false;
  }
  outVal = neg ? -acc : acc;
  return true;
}

inline bool matchToken(const uint8_t* p, size_t len, const char* tok) {
  const size_t tlen = strlen(tok);
  return len == tlen && memcmp(p, tok, tlen) == 0;
}

void handleCommand(const uint8_t* p, size_t len) {
  if (otaActive || len == 0) return;
  lastActivityMs = millis();

  if (matchToken(p, len, "SLEEP"))     { enterStandbyMode(); return; }
  if (matchToken(p, len, "WAKE"))      { exitStandbyMode();  return; }
  if (matchToken(p, len, "DEEPSLEEP")) { deepSleepScheduled = true; return; }

  if (len >= 3 && p[1] == ':') {
    int val = 0;
    if (p[0] == 'A' && parseIntRange(p, len, 2, len, val)) { setTiltDeg(val); return; }
    if (p[0] == 'P' && parseIntRange(p, len, 2, len, val)) { setMaxPwm(val);  return; }
  }

  if (len == 1 && p[0] == 'X') {
    haltActuators(false);
    lastWsPacketMs = millis();
    return;
  }

  if (standbyMode) return;

  if (len == 1 && p[0] == 'S') {
    targetPwm        = 0;
    targetServoAngle = SERVO_CENTER;
    lastWsPacketMs   = millis();
    failsafeTripped  = false;
    return;
  }

  // Slider + Drive command: "G<dir>,<angle>" (e.g. "G1,72", "G-1,110", "G0,90")
  if (len >= 4 && p[0] == 'G') {
    size_t comma = 0;
    for (size_t i = 1; i < len; ++i) {
      if (p[i] == ',') { comma = i; break; }
    }
    int dir = 0, ang = SERVO_CENTER;
    if (comma > 1 && parseIntRange(p, len, 1, comma, dir) &&
        parseIntRange(p, len, comma + 1, len, ang)) {
      targetPwm        = (dir > 0) ? maxPwm : (dir < 0) ? -static_cast<int16_t>(maxPwm) : 0;
      targetServoAngle = clampServoToLimit(ang);  // Hard-locked to [90-tiltDeg, 90+tiltDeg]
      lastWsPacketMs   = millis();
      failsafeTripped  = false;
    }
  }
}

void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
  if (type == WStype_TEXT) {
    handleCommand(payload, length);
  } else if (type == WStype_CONNECTED) {
    clientSeenSinceBoot = true;
    timerWakePending    = false;
    lastActivityMs      = millis();
    lastWsPacketMs      = lastActivityMs;
    sendConfig(num);
  } else if (type == WStype_DISCONNECTED) {
    if (!otaActive && !standbyMode && webSocket.connectedClients() == 0) {
      haltActuators(false);
    }
  }
}

// ============================================================================
// 7. CONTROL LOOP & SERIAL CLI
// ============================================================================

void updateControlLoop(uint32_t now) {
  if (otaActive) return;

  if (standbyDetachPending && static_cast<int32_t>(now - standbyDetachAtMs) >= 0) {
    standbyDetachPending = false;
    if (pendulumServo.attached()) pendulumServo.detach();
    setCpuFrequencyMhz(80);
    WiFi.setSleep(true);
    Serial.println("[PWR] STANDBY active (80 MHz, servo detached)");
  }

  if (standbyMode) return;

  if (!failsafeTripped && (now - lastWsPacketMs > WS_WATCHDOG_MS)) {
    haltActuators(false);
    return;
  }

  if (now - lastControlTickMs < CONTROL_TICK_MS) return;
  lastControlTickMs = now;

  // Enforce servo limit on every tick
  const uint8_t boundedAngle = clampServoToLimit(targetServoAngle);
  if (pendulumServo.attached() && currentServoAngle != boundedAngle) {
    currentServoAngle = boundedAngle;
    pendulumServo.write(currentServoAngle);
  }

  if (currentPwm < targetPwm) {
    int16_t next = currentPwm + RAMP_STEP;
    if (currentPwm < 0 && next > 0) next = 0;
    currentPwm = (next > targetPwm) ? targetPwm : next;
  } else if (currentPwm > targetPwm) {
    int16_t next = currentPwm - RAMP_STEP;
    if (currentPwm > 0 && next < 0) next = 0;
    currentPwm = (next < targetPwm) ? targetPwm : next;
  }

  if (currentPwm > 0) {
    forward(motorA, motorB, currentPwm);
  } else if (currentPwm < 0) {
    back(motorA, motorB, -currentPwm);
  } else {
    brake(motorA, motorB);
    digitalWrite(STBY_PIN, LOW);
  }
}

void pollSerialCli() {
  while (Serial.available() > 0) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\r' || ch == '\n') {
      if (serialIdx > 0) {
        serialBuf[serialIdx] = '\0';
        serialIdx = 0;
        lastActivityMs = millis();
        if (strncasecmp(serialBuf, "ANGLE=", 6) == 0) {
          setTiltDeg(atoi(serialBuf + 6));
        } else if (strncasecmp(serialBuf, "PWM=", 4) == 0) {
          setMaxPwm(atoi(serialBuf + 4));
        } else if (strcasecmp(serialBuf, "STATUS") == 0) {
          Serial.printf("[STATUS] tilt=%u (%u..%u) pwm=%u standby=%d ws=%u sta=%u cpu=%uMHz\n",
                        tiltDeg, servoLeft, servoRight, maxPwm,
                        standbyMode ? 1 : 0, webSocket.connectedClients(),
                        WiFi.softAPgetStationNum(), ESP.getCpuFreqMHz());
        } else {
          Serial.println("[CLI] ANGLE=5..65 | PWM=30..255 | STATUS");
        }
      }
    } else if (serialIdx < sizeof(serialBuf) - 1) {
      serialBuf[serialIdx++] = ch;
    }
  }
}

// ============================================================================
// 8. HTTP SERVER & WEB OTA
// ============================================================================

inline void markClientActive() {
  clientSeenSinceBoot = true;
  timerWakePending    = false;
  lastActivityMs      = millis();
}

void setupWebServer() {
  server.on("/", HTTP_GET, []() {
    markClientActive();
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html", INDEX_HTML);
  });

#ifdef ENABLE_WEB_OTA
  server.on("/update", HTTP_GET, []() {
    markClientActive();
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html", UPDATE_HTML);
  });

  server.on(
    "/update",
    HTTP_POST,
    []() {
      const bool ok = !Update.hasError();
      server.sendHeader("Connection", "close");
      server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "FAIL");
      if (ok) {
        rebootScheduled = true;
        rebootAtMs      = millis() + 400;
      }
    },
    []() {
      HTTPUpload& up = server.upload();
      if (up.status == UPLOAD_FILE_START) {
        enterOtaSafeMode();
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
      } else if (up.status == UPLOAD_FILE_WRITE) {
        if (Update.write(up.buf, up.currentSize) != up.currentSize) Update.printError(Serial);
      } else if (up.status == UPLOAD_FILE_END) {
        if (!Update.end(true)) Update.printError(Serial);
      } else if (up.status == UPLOAD_FILE_ABORTED) {
        Update.abort();
      }
    }
  );
#endif

  server.onNotFound([]() {
    markClientActive();
    server.sendHeader("Location", "/", true);
    server.send(302, "text/plain", "");
  });

  server.begin();
}

// ============================================================================
// 9. ARDUINO ENTRY POINTS
// ============================================================================

void setup() {
  gpio_hold_dis(static_cast<gpio_num_t>(STBY_PIN));
  pinMode(STBY_PIN, OUTPUT);
  digitalWrite(STBY_PIN, LOW);
  brake(motorA, motorB);

  setCpuFrequencyMhz(240);
  Serial.begin(115200);
  delay(50);

  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER) {
    timerWakePending = true;
  }

  loadConfig();
  ESP32PWM::allocateTimer(3);
  attachServoCentered();

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(AP_IP, AP_GW, AP_MASK);
#ifdef TEMPORARY_AP_KEY
  snprintf(AP_PASS, sizeof(AP_PASS), "%08lx%08lx%08lx",
           (unsigned long)esp_random(), (unsigned long)esp_random(), (unsigned long)esp_random());
  Serial.printf("Temporary Wi-Fi key: %s\n", AP_PASS);
#endif
  if (!WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL)) {
    Serial.println("Access point failed. Check configuration and reset.");
    while (true) delay(1000);
  }
  WiFi.setSleep(false);

  setupWebServer();
  webSocket.begin();
  webSocket.onEvent(onWebSocketEvent);

  bootMs = lastWsPacketMs = lastControlTickMs = lastActivityMs = millis();
  Serial.printf("[READY] %s @ %u.%u.%u.%u | tilt=%u pwm=%u\n",
                AP_SSID, AP_IP[0], AP_IP[1], AP_IP[2], AP_IP[3], tiltDeg, maxPwm);
}

void loop() {
  server.handleClient();
  webSocket.loop();
  pollSerialCli();

  const uint32_t now = millis();
  updateControlLoop(now);

  if (timerWakePending) {
    if (WiFi.softAPgetStationNum() > 0 || clientSeenSinceBoot) {
      timerWakePending    = false;
      clientSeenSinceBoot = true;
      lastActivityMs      = now;
    } else if (now - bootMs >= TIMER_WAKE_WINDOW_MS) {
      enterDeepSleep("12s timer window elapsed");
    }
  }

  if (deepSleepScheduled && !otaActive) {
    deepSleepScheduled = false;
    enterDeepSleep("Web UI");
  }
  if (!otaActive && (now - lastActivityMs >= AUTO_DEEPSLEEP_IDLE_MS)) {
    enterDeepSleep("10-min idle");
  }

  if (rebootScheduled && static_cast<int32_t>(now - rebootAtMs) >= 0) {
    delay(50);
    ESP.restart();
  }
}
