#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>

const char* ssid     = "ESP32_BOT";
const char* password = "12345678";
WebServer server(80);

// ================= MOTOR PINS =================
const int ENA = 12;
const int IN1 = 14;
const int IN2 = 27;
const int ENB = 33;
const int IN3 = 26;
const int IN4 = 25;

// ================= ULTRASONIC =================
const int trigF = 5;
const int echoF = 18;
const int trigB = 19;
const int echoB = 21;

const int p3v3 = 15;

// ================= IR SENSORS =================
const int irLeft  = 34;
const int irRight = 35;

// ================= MQ9 SENSORS =================
const int MQ9_LPG = 32;
const int MQ9_CO  = 36;

#define RL           10000.0
#define Vc_5V        5.0
#define Vc_33V       3.3
#define ADC_MAX      4095.0
#define Ro           4533.0

#define CO_SAFE         13
#define CO_CRITICAL     16
#define LPG_WARNING     13
#define LPG_CRITICAL    16

float g_co        = 0;
float g_lpg       = 0;
int   g_co_alert  = 0;
int   g_lpg_alert = 0;

// ================= BUZZER =================
const int BUZZER_PIN = 4;
bool buzzerReady = false;
bool buzzerOn    = false;

void updateBuzzer() {
  if (!buzzerReady) { digitalWrite(BUZZER_PIN, HIGH); return; }
  bool shouldBeep = (g_co_alert > 0 || g_lpg_alert > 0);
  if (shouldBeep && !buzzerOn)      { digitalWrite(BUZZER_PIN, LOW);  buzzerOn = true;  }
  else if (!shouldBeep && buzzerOn) { digitalWrite(BUZZER_PIN, HIGH); buzzerOn = false; }
}

// ================= MPU6050 =================
#define MPU_ADDR      0x68
#define CALIB_N       1000
#define DT_MS         10
#define GYRO_SCALE    131.0f
#define DEAD_ZONE_DPS 1.0f

int16_t rAx, rAy, rAz, rGx, rGy, rGz;
float   biasGz   = 0;
float   mpuYaw   = 0;
bool    mpuReady = false;
unsigned long lastMpuT = 0;

void mpu_write(byte reg, byte val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission(true);
}

void mpu_read() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);
  rAx = Wire.read()<<8|Wire.read();
  rAy = Wire.read()<<8|Wire.read();
  rAz = Wire.read()<<8|Wire.read();
  Wire.read(); Wire.read();
  rGx = Wire.read()<<8|Wire.read();
  rGy = Wire.read()<<8|Wire.read();
  rGz = Wire.read()<<8|Wire.read();
}

void calibrateMPU() {
  Serial.println("# Hold STILL — calibrating...");
  long sum = 0;
  for (int i = 0; i < CALIB_N; i++) { mpu_read(); sum += rGz; delay(2); }
  biasGz = (float)sum / CALIB_N;
  Serial.print("# Bias: "); Serial.println(biasGz, 3);
  lastMpuT = millis();
  mpuReady = true;
}

void updateMPU() {
  if (!mpuReady) return;
  unsigned long now = millis();
  if (now - lastMpuT < DT_MS) return;
  float dt = (now - lastMpuT) / 1000.0f;
  if (dt > 0.05f) dt = DT_MS / 1000.0f;
  lastMpuT = now;
  mpu_read();
  float gz_dps = ((float)rGz - biasGz) / GYRO_SCALE;
  if (fabsf(gz_dps) < DEAD_ZONE_DPS) {
    gz_dps = 0.0f;
    biasGz = biasGz * 0.999f + (float)rGz * 0.001f;
  }
  mpuYaw += gz_dps * dt;
  while (mpuYaw >  180.0f) mpuYaw -= 360.0f;
  while (mpuYaw < -180.0f) mpuYaw += 360.0f;
}

// ================= GAS =================
float readRs(int pin, float Vc) {
  int raw = analogRead(pin);
  if (raw <= 0) return -1;
  float Vout = (raw / ADC_MAX) * 3.3;
  if (Vout <= 0) return -1;
  return RL * (Vc - Vout) / Vout;
}

void readGas() {
  float Rs_co = readRs(MQ9_CO, Vc_33V);
  if (Rs_co > 0) {
    float ratio = Rs_co / Ro;
    g_co = pow(10, (-0.770 * log10(ratio) + 1.700));
    if      (g_co > CO_CRITICAL) g_co_alert = 2;
    else if (g_co > CO_SAFE)     g_co_alert = 1;
    else                          g_co_alert = 0;
  }
  float Rs_lpg = readRs(MQ9_LPG, Vc_5V);
  if (Rs_lpg > 0) {
    float ratio = Rs_lpg / Ro;
    g_lpg = pow(10, (-0.450 * log10(ratio) + 1.500));
    if      (g_lpg > LPG_CRITICAL) g_lpg_alert = 2;
    else if (g_lpg > LPG_WARNING)  g_lpg_alert = 1;
    else                            g_lpg_alert = 0;
  }
}

// ================= SPEED =================
int speedVal     = 180;
int baseSpeed    = 130;
int wiggleOffset = 6;
bool wiggle      = false;

// ================= MODE FLAG =================
bool autoMode = false;

// ================= MOVE STATE =================
volatile uint8_t botMoveState = 0;

// ================= NON-BLOCKING AUTO STATE MACHINE =================
enum AutoPhase {
  AP_SENSE,
  AP_BACKING,
  AP_TURN_RIGHT,
  AP_TURN_LEFT
};
AutoPhase     autoPhase      = AP_SENSE;
unsigned long autoPhaseStart = 0;
unsigned long lastSenseTime  = 0;
#define SENSE_INTERVAL  80
#define BACK_DURATION   250
#define TURN_DURATION   140

// ================= DISTANCE =================
long getDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH); delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long d = pulseIn(echoPin, HIGH, 15000) * 0.034 / 2;
  return d == 0 ? 100 : d;
}

// ================= MOTOR PRIMITIVES =================
void stopBot() {
  botMoveState = 0;
  ledcWrite(ENA, 0); ledcWrite(ENB, 0);
  digitalWrite(IN1,LOW); digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW); digitalWrite(IN4,LOW);
}
void forward() {
  botMoveState = 1;
  digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);
  digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
  ledcWrite(ENA, speedVal); ledcWrite(ENB, speedVal);
}
void backward() {
  botMoveState = 2;
  digitalWrite(IN1,LOW);  digitalWrite(IN2,HIGH);
  digitalWrite(IN3,LOW);  digitalWrite(IN4,HIGH);
  ledcWrite(ENA, speedVal); ledcWrite(ENB, speedVal+25);
}
void left() {
  botMoveState = 3;
  digitalWrite(IN1,LOW);  digitalWrite(IN2,HIGH);
  digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
  ledcWrite(ENA, speedVal); ledcWrite(ENB, speedVal);
}
void right() {
  botMoveState = 4;
  digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW);  digitalWrite(IN4,HIGH);
  ledcWrite(ENA, speedVal); ledcWrite(ENB, speedVal);
}
void autoForward() {
  botMoveState = 1;
  digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);
  digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
  int ls = baseSpeed, rs = baseSpeed + 2;
  if (wiggle) ls -= wiggleOffset; else rs -= wiggleOffset;
  wiggle = !wiggle;
  ledcWrite(ENA, ls); ledcWrite(ENB, rs);
}
void autoBackward() {
  botMoveState = 2;
  digitalWrite(IN1,LOW); digitalWrite(IN2,HIGH);
  digitalWrite(IN3,LOW); digitalWrite(IN4,HIGH);
  ledcWrite(ENA, baseSpeed); ledcWrite(ENB, baseSpeed);
}
void autoTurnRight() {
  botMoveState = 4;
  digitalWrite(IN1,LOW);  digitalWrite(IN2,HIGH);
  digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
  ledcWrite(ENA, baseSpeed); ledcWrite(ENB, baseSpeed);
}
void autoTurnLeft() {
  botMoveState = 3;
  digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW);  digitalWrite(IN4,HIGH);
  ledcWrite(ENA, baseSpeed); ledcWrite(ENB, baseSpeed);
}

void runAutoTick() {
  unsigned long now = millis();

  if (autoPhase == AP_BACKING) {
    if (now - autoPhaseStart >= BACK_DURATION) {
      autoTurnRight();
      autoPhase = AP_TURN_RIGHT;
      autoPhaseStart = now;
    }
    return;
  }
  if (autoPhase == AP_TURN_RIGHT) {
    if (now - autoPhaseStart >= TURN_DURATION) {
      stopBot(); autoPhase = AP_SENSE;
    }
    return;
  }
  if (autoPhase == AP_TURN_LEFT) {
    if (now - autoPhaseStart >= TURN_DURATION) {
      stopBot(); autoPhase = AP_SENSE;
    }
    return;
  }

  if (now - lastSenseTime < SENSE_INTERVAL) return;
  lastSenseTime = now;

  long frontDist = getDistance(trigF, echoF);
  long backDist  = getDistance(trigB, echoB);
  int  leftIR    = digitalRead(irLeft);
  int  rightIR   = digitalRead(irRight);

  Serial.print("F:"); Serial.print(frontDist);
  Serial.print(" B:"); Serial.print(backDist);
  Serial.print(" LIR:"); Serial.print(leftIR);
  Serial.print(" RIR:"); Serial.print(rightIR);
  Serial.print(" YAW:"); Serial.print(mpuYaw,1);
  Serial.print(" CO:"); Serial.print(g_co);
  Serial.print(" LPG:"); Serial.println(g_lpg);

  if (frontDist < 15) {
    stopBot();
    if (backDist > 15) {
      autoBackward();
      autoPhase = AP_BACKING;
    } else {
      autoTurnRight();
      autoPhase = AP_TURN_RIGHT;
    }
    autoPhaseStart = now;
  } else if (leftIR == 0) {
    autoTurnRight();
    autoPhase = AP_TURN_RIGHT;
    autoPhaseStart = now;
  } else if (rightIR == 0) {
    autoTurnLeft();
    autoPhase = AP_TURN_LEFT;
    autoPhaseStart = now;
  } else {
    autoForward();
    autoPhase = AP_SENSE;
  }
}

// ================= DASHBOARD =================
String page = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
body{ margin:0; background:#0f1117; color:white; font-family:Arial; height:100vh; width:100vw; overflow:hidden; }
.dashboard{ display:grid; grid-template-columns:1fr 1fr; grid-template-rows:1fr 1fr; height:100vh; width:100vw; }
.camera{ grid-column:1; grid-row:1; border:2px solid #333; background:black; display:flex; align-items:center; justify-content:center; overflow:hidden; }
.camera img{ width:100%; height:100%; object-fit:contain; transform:scaleY(-1) rotate(180deg); }
.map{ grid-column:2; grid-row:1; border:2px solid #333; position:relative; overflow:hidden; background:#0a0e17; }
#mapCanvas{ display:block; }
#mapOverlay{ position:absolute; bottom:6px; right:6px; display:flex; flex-direction:column; gap:4px; align-items:flex-end; }
#mapOverlay button{ width:90px; height:26px; font-size:10px; font-weight:700; letter-spacing:1px; border-radius:6px; border:none; background:#1c2333; color:#7a8aaa; cursor:pointer; }
#mapOverlay button:hover{ background:#263047; color:#c0cdee; }
.bottom{ grid-column:1/span 2; grid-row:2; display:grid; grid-template-columns:1fr 1fr 1fr 1fr; grid-template-rows:1fr 1fr; }
.controls{ grid-column:1; grid-row:1/span 2; border:2px solid #333; display:flex; flex-direction:column; align-items:center; justify-content:center; }
.dpad{ display:grid; grid-template-columns:72px 72px 72px; grid-template-rows:72px 72px 72px; gap:6px; }
.dpad button{ width:72px; height:72px; font-size:22px; border:none; border-radius:12px; background:#1c2333; color:#7a8aaa; cursor:pointer; transition:background 0.1s,color 0.1s,transform 0.08s; touch-action:none; -webkit-user-select:none; user-select:none; display:flex; align-items:center; justify-content:center; box-shadow:0 4px 10px rgba(0,0,0,0.4); }
.dpad button:hover{ background:#263047; color:#c0cdee; }
.dpad button.active{ background:#4f8cff !important; color:white !important; transform:scale(0.92); box-shadow:0 0 16px rgba(79,140,255,0.5); }
.dpad .stop-btn{ background:#1e1420; color:#f87171; font-size:10px; font-weight:800; letter-spacing:1.5px; border-radius:50%; }
.dpad .stop-btn:hover{ background:#f87171; color:white; }
.dpad .empty{ background:transparent !important; box-shadow:none !important; pointer-events:none; }
.mode{ grid-column:2; grid-row:1/span 2; border:2px solid #333; display:flex; flex-direction:column; align-items:center; justify-content:center; gap:15px; }
.mq1{ grid-column:3; grid-row:1; border:2px solid #333; background:#0a0e17; display:flex; flex-direction:column; align-items:center; justify-content:center; gap:6px; padding:10px; }
.mq2{ grid-column:4; grid-row:1; border:2px solid #333; background:#0a0e17; display:flex; flex-direction:column; align-items:center; justify-content:center; gap:6px; padding:10px; }
.mq-title{ font-size:10px; font-weight:700; letter-spacing:1.5px; color:#556080; text-transform:uppercase; margin-bottom:2px; }
.mq-ppm{ font-size:26px; font-weight:700; color:#4f8cff; line-height:1; }
.mq-unit{ font-size:11px; color:#445066; margin-top:-2px; }
.mq-status{ margin-top:4px; font-size:10px; font-weight:700; letter-spacing:1px; padding:3px 12px; border-radius:20px; background:#12192a; color:#4ade80; border:1px solid #1e3a1e; }
.mq-status.warn{ color:#facc15; background:#1e1a06; border-color:#3a3010; }
.mq-status.crit{ color:#f87171; background:#1e0606; border-color:#3a1010; animation:blink 0.5s infinite; }
@keyframes blink{ 0%,100%{opacity:1;} 50%{opacity:0.2;} }
.buttonbox{ grid-column:3/span 2; grid-row:2; border:2px solid #333; display:flex; align-items:center; justify-content:center; gap:16px; }
button{ width:110px; height:60px; font-size:16px; border:none; border-radius:10px; background:#2c3240; color:white; cursor:pointer; transition:background 0.1s; touch-action:none; -webkit-user-select:none; user-select:none; }
button:hover{ background:#3a4560; }
.active{ background:#4f8cff !important; }
.mode button{ width:150px; }

/* ── Gas graph panel ── */
#gasPanel{
  display:none;
  position:fixed;
  top:50%; left:50%;
  transform:translate(-50%,-50%);
  background:#0d1120;
  border:2px solid #1e2d4a;
  border-radius:12px;
  padding:16px 16px 10px 16px;
  z-index:999;
  width:370px;
  box-shadow:0 8px 40px rgba(0,0,0,0.8);
}
#gasPanel .close-btn{
  position:absolute; top:8px; right:10px;
  width:auto; height:auto;
  padding:2px 10px; font-size:12px;
  background:#1c2333; color:#7a8aaa;
  border-radius:6px; border:none; cursor:pointer;
}
#gasPanel .close-btn:hover{ background:#263047; color:#c0cdee; }
.graph-label{
  font-size:10px; font-weight:700;
  letter-spacing:1.5px; margin-bottom:4px; margin-top:0;
}
</style>

<script>
let manualMode = false

function send(cmd){ fetch("/"+cmd) }
function highlight(btn){
  document.querySelectorAll(".dir").forEach(b=>b.classList.remove("active"))
  if(btn) btn.classList.add("active")
}
function stop(){ send("stop"); highlight() }
function hold(cmd,btn){ if(!manualMode) return; send(cmd); highlight(btn) }
function setManual(){
  manualMode=true; send("setManual")
  document.getElementById("manualBtn").classList.add("active")
  document.getElementById("autoBtn").classList.remove("active")
}
function setAuto(){
  manualMode=false; send("setAuto")
  document.getElementById("autoBtn").classList.add("active")
  document.getElementById("manualBtn").classList.remove("active")
  highlight()
}
document.addEventListener("keydown",function(e){
  if(!manualMode||e.repeat) return
  if(e.key==="w"||e.key==="ArrowUp")   {send("forward");highlight(document.getElementById("btnF"))}
  if(e.key==="s"||e.key==="ArrowDown") {send("back");   highlight(document.getElementById("btnB"))}
  if(e.key==="a"||e.key==="ArrowLeft") {send("right");  highlight(document.getElementById("btnL"))}
  if(e.key==="d"||e.key==="ArrowRight"){send("left");   highlight(document.getElementById("btnR"))}
})
document.addEventListener("keyup",function(){ stop() })

function alertClass(a){
  if(a===2) return ["CRITICAL","crit"]
  if(a===1) return ["WARNING","warn"]
  return ["SAFE",""]
}
function updateGas(){
  fetch("/gas").then(r=>r.json()).then(d=>{
    document.getElementById("co-ppm").textContent=d.co.toFixed(1)
    let [cs,cc]=alertClass(d.co_alert)
    let cst=document.getElementById("co-status"); cst.textContent=cs; cst.className="mq-status "+cc
    document.getElementById("lpg-ppm").textContent=d.lpg.toFixed(1)
    let [ls,lc]=alertClass(d.lpg_alert)
    let lst=document.getElementById("lpg-status"); lst.textContent=ls; lst.className="mq-status "+lc
  }).catch(()=>{})
}
setInterval(updateGas,1000)
window.addEventListener("load",updateGas)

let camReconnectTimer=null
function scheduleReconnect(){
  if(camReconnectTimer) return
  camReconnectTimer=setTimeout(function(){
    camReconnectTimer=null
    var img=document.getElementById("camStream"); if(!img) return
    img.src=""
    setTimeout(function(){ img.src="http://192.168.4.2/stream?"+Date.now() },1000)
  },3000)
}
setInterval(function(){
  var img=document.getElementById("camStream")
  if(img&&img.complete&&img.naturalWidth===0) scheduleReconnect()
},5000)


// ════════════════════════════════════════════════
//  GAS GRAPH
// ════════════════════════════════════════════════

const GAS_WINDOW = 5000
let gasHistory   = []
let graphActive  = false

function toggleGraph(){
  graphActive = !graphActive
  document.getElementById('gasPanel').style.display = graphActive ? 'block' : 'none'
  document.getElementById('graphBtn').classList.toggle('active', graphActive)
}

function recordGasSample(co, lpg){
  const now = Date.now()
  gasHistory.push({t:now, co, lpg})
  const cutoff = now - GAS_WINDOW
  gasHistory = gasHistory.filter(s => s.t >= cutoff)
}

// Collect gas samples every 500ms from the displayed values
setInterval(()=>{
  const co  = parseFloat(document.getElementById('co-ppm').textContent)
  const lpg = parseFloat(document.getElementById('lpg-ppm').textContent)
  if(!isNaN(co) && !isNaN(lpg)) recordGasSample(co, lpg)
}, 500)

function drawGasGraph(){
  if(!graphActive) return
  const now    = Date.now()
  const cutoff = now - GAS_WINDOW

  ;['co','lpg'].forEach(gas => {
    const canvas = document.getElementById(gas+'Graph')
    if(!canvas) return
    const ctx = canvas.getContext('2d')
    const W = canvas.width, H = canvas.height

    ctx.fillStyle='#080c14'; ctx.fillRect(0,0,W,H)

    const samples = gasHistory.filter(s => s.t >= cutoff)
    if(samples.length < 2){
      ctx.fillStyle='#2a3550'; ctx.font='11px monospace'; ctx.textAlign='center'
      ctx.fillText('waiting for data...', W/2, H/2+4)
      ctx.textAlign='left'; return
    }

    const vals = samples.map(s => s[gas])
    let minV = Math.min(...vals), maxV = Math.max(...vals)
    if(maxV - minV < 2){ minV -= 1; maxV += 1 }
    const range = maxV - minV || 1

    const threshWarn = 13
    const threshCrit = 16
    const lineColor  = gas==='co' ? '#4f8cff' : '#f87171'

    function vy(v){ return H - 6 - ((v - minV) / range) * (H - 14) }
    function tx(t){ return ((t - cutoff) / GAS_WINDOW) * W }

    // Warning line
    if(threshWarn >= minV && threshWarn <= maxV){
      ctx.strokeStyle='rgba(250,204,21,0.35)'; ctx.lineWidth=1; ctx.setLineDash([3,3])
      ctx.beginPath(); ctx.moveTo(0,vy(threshWarn)); ctx.lineTo(W,vy(threshWarn)); ctx.stroke()
      ctx.fillStyle='rgba(250,204,21,0.5)'; ctx.font='8px monospace'
      ctx.fillText('WARN',2,vy(threshWarn)-2)
    }
    // Critical line
    if(threshCrit >= minV && threshCrit <= maxV){
      ctx.strokeStyle='rgba(248,113,113,0.4)'; ctx.lineWidth=1
      ctx.beginPath(); ctx.moveTo(0,vy(threshCrit)); ctx.lineTo(W,vy(threshCrit)); ctx.stroke()
      ctx.fillStyle='rgba(248,113,113,0.6)'; ctx.font='8px monospace'
      ctx.fillText('CRIT',2,vy(threshCrit)-2)
    }
    ctx.setLineDash([])

    // Fill under curve
    ctx.beginPath()
    ctx.moveTo(tx(samples[0].t), H)
    samples.forEach(s => ctx.lineTo(tx(s.t), vy(s[gas])))
    ctx.lineTo(tx(samples[samples.length-1].t), H)
    ctx.closePath()
    ctx.fillStyle = gas==='co'
      ? 'rgba(79,140,255,0.09)'
      : 'rgba(248,113,113,0.09)'
    ctx.fill()

    // Line
    ctx.beginPath()
    ctx.moveTo(tx(samples[0].t), vy(samples[0][gas]))
    samples.forEach(s => ctx.lineTo(tx(s.t), vy(s[gas])))
    ctx.strokeStyle=lineColor; ctx.lineWidth=1.8; ctx.stroke()

    // Current value label top-right
    const last = samples[samples.length-1]
    const alertLvl = last[gas] > threshCrit ? 2 : last[gas] > threshWarn ? 1 : 0
    const labelCol = ['#4ade80','#facc15','#f87171'][alertLvl]
    ctx.fillStyle=labelCol; ctx.font='bold 11px monospace'; ctx.textAlign='right'
    ctx.fillText(last[gas].toFixed(1)+' ppm', W-3, 13)
    ctx.textAlign='left'

    // Y min/max
    ctx.fillStyle='#2a3550'; ctx.font='8px monospace'
    ctx.fillText(maxV.toFixed(0), 3, 10)
    ctx.fillText(minV.toFixed(0), 3, H-3)

    // Time axis ticks
    ctx.fillStyle='#1e2d4a'
    for(let s=0; s<=5; s++){
      const tx2 = (s/5)*W
      ctx.fillRect(tx2, H-3, 1, 3)
    }
  })
}


// ════════════════════════════════════════════════
//  DEAD-RECKONING MAP  — heading from MPU, gas-colored path + markers
// ════════════════════════════════════════════════

const FWD_SPEED  = 0.07
const YAW_SIGN   = -1
const STATE_NAMES = ["IDLE","FWD","BWD","L-TURN","R-TURN"]

const SEG_COLOR = [
  (t) => `rgba(79,140,255,${0.15+0.85*t})`,
  ()  => `rgba(250,204,21,0.85)`,
  ()  => `rgba(248,113,113,0.95)`
]

const MAP = {
  path:    [{x:0,y:0,g:0}],
  markers: [],
  x:0, y:0, heading:0,
  lastMarkerX: 0, lastMarkerY: 0,

  updatePos(stateNum, dt, gasLevel){
    if(stateNum===0 || dt<=0) return
    const r = this.heading * Math.PI / 180
    if(stateNum===1){ this.x+=Math.sin(r)*FWD_SPEED*dt; this.y-=Math.cos(r)*FWD_SPEED*dt }
    if(stateNum===2){ this.x-=Math.sin(r)*FWD_SPEED*dt; this.y+=Math.cos(r)*FWD_SPEED*dt }
    const last = this.path[this.path.length-1]
    if((this.x-last.x)**2+(this.y-last.y)**2 > 4){
      this.path.push({x:this.x, y:this.y, g:gasLevel})
      // Drop a marker for warn/crit — throttle to 1 per 15 world-units
      if(gasLevel > 0){
        const md2 = (this.x-this.lastMarkerX)**2+(this.y-this.lastMarkerY)**2
        if(this.markers.length===0 || md2 > 225){
          this.markers.push({x:this.x, y:this.y, g:gasLevel})
          this.lastMarkerX=this.x; this.lastMarkerY=this.y
        }
      }
    }
  },

  reset(){
    this.x=0; this.y=0; this.heading=0
    this.path=[{x:0,y:0,g:0}]
    this.markers=[]
    this.lastMarkerX=0; this.lastMarkerY=0
  }
}

let lastPollTime    = Date.now()
let currentStateNum = 0
let currentGas      = 0
let mpuConnected    = false

async function pollState(){
  try{
    const r   = await fetch('/state')
    const d   = await r.json()
    const now = Date.now()
    const dt  = now - lastPollTime
    lastPollTime = now
    currentStateNum = d.s
    currentGas      = d.g
    MAP.heading = ((d.yaw * YAW_SIGN) % 360 + 360) % 360
    MAP.updatePos(d.s, dt, d.g)
    mpuConnected = true
  } catch(e){ mpuConnected=false }
}
setInterval(pollState, 100)

function resizeMapCanvas(){
  const div    = document.getElementById('mapDiv')
  const canvas = document.getElementById('mapCanvas')
  if(!div||!canvas) return
  canvas.width=div.clientWidth; canvas.height=div.clientHeight
}
window.addEventListener('load', resizeMapCanvas)
window.addEventListener('resize', resizeMapCanvas)

function drawMap(){
  const canvas = document.getElementById('mapCanvas')
  if(!canvas) return
  const ctx = canvas.getContext('2d')
  const W = canvas.width, H = canvas.height
  if(!W||!H) return

  ctx.fillStyle='#0a0e17'; ctx.fillRect(0,0,W,H)

  // Auto-fit
  let minX=MAP.x,maxX=MAP.x,minY=MAP.y,maxY=MAP.y
  for(const p of MAP.path){
    if(p.x<minX)minX=p.x; if(p.x>maxX)maxX=p.x
    if(p.y<minY)minY=p.y; if(p.y>maxY)maxY=p.y
  }
  if(0<minX)minX=0; if(0>maxX)maxX=0
  if(0<minY)minY=0; if(0>maxY)maxY=0

  const pad=36
  const worldW=(maxX-minX)||30
  const worldH=(maxY-minY)||30
  const scale=Math.min((W-2*pad)/worldW,(H-2*pad)/worldH,10)
  const viewCX=(minX+maxX)/2, viewCY=(minY+maxY)/2

  const wx = x => W/2+(x-viewCX)*scale
  const wy = y => H/2+(y-viewCY)*scale

  // Grid
  const rawStep=40/scale
  const mag=Math.pow(10,Math.floor(Math.log10(rawStep)))
  const gridStep=(rawStep/mag>=5)?mag*5:(rawStep/mag>=2)?mag*2:mag

  ctx.strokeStyle='#151d2e'; ctx.lineWidth=0.5
  const gx0=Math.floor(minX/gridStep-2)*gridStep, gx1=Math.ceil(maxX/gridStep+2)*gridStep
  const gy0=Math.floor(minY/gridStep-2)*gridStep, gy1=Math.ceil(maxY/gridStep+2)*gridStep
  for(let gx=gx0;gx<=gx1;gx+=gridStep){ctx.beginPath();ctx.moveTo(wx(gx),0);ctx.lineTo(wx(gx),H);ctx.stroke()}
  for(let gy=gy0;gy<=gy1;gy+=gridStep){ctx.beginPath();ctx.moveTo(0,wy(gy));ctx.lineTo(W,wy(gy));ctx.stroke()}

  // Axes
  ctx.strokeStyle='#1e2d4a'; ctx.lineWidth=1; ctx.setLineDash([4,4])
  ctx.beginPath();ctx.moveTo(wx(0)-999,wy(0));ctx.lineTo(wx(0)+999,wy(0));ctx.stroke()
  ctx.beginPath();ctx.moveTo(wx(0),wy(0)-999);ctx.lineTo(wx(0),wy(0)+999);ctx.stroke()
  ctx.setLineDash([])

  // Path
  const n=MAP.path.length
  for(let i=1;i<n;i++){
    const t=i/n
    const g=MAP.path[i].g
    ctx.strokeStyle=SEG_COLOR[g](t)
    ctx.lineWidth=g>0?2.8:1.8
    ctx.beginPath()
    ctx.moveTo(wx(MAP.path[i-1].x),wy(MAP.path[i-1].y))
    ctx.lineTo(wx(MAP.path[i].x),  wy(MAP.path[i].y))
    ctx.stroke()
  }
  // Live tail
  if(n>0){
    const lp=MAP.path[n-1]
    const g=currentGas
    ctx.strokeStyle=SEG_COLOR[g](1); ctx.lineWidth=g>0?2.8:1.8
    ctx.beginPath(); ctx.moveTo(wx(lp.x),wy(lp.y)); ctx.lineTo(wx(MAP.x),wy(MAP.y)); ctx.stroke()
  }

  // ── Gas alert markers ──
  const pulse = 0.5 + 0.5*Math.sin(Date.now()/250)
  for(const m of MAP.markers){
    const mx=wx(m.x), my=wy(m.y)
    const col   = m.g===2 ? '#f87171' : '#facc15'
    const icon  = m.g===2 ? '!' : '?'

    // Pulsing outer ring for critical
    if(m.g===2){
      ctx.beginPath(); ctx.arc(mx,my,10+pulse*5,0,Math.PI*2)
      ctx.strokeStyle=`rgba(248,113,113,${0.15+0.3*pulse})`
      ctx.lineWidth=1.5; ctx.stroke()
    }
    // Filled circle
    ctx.beginPath(); ctx.arc(mx,my,8,0,Math.PI*2)
    ctx.fillStyle=col
    ctx.shadowColor=col; ctx.shadowBlur=10; ctx.fill(); ctx.shadowBlur=0
    // Border
    ctx.strokeStyle='#0a0e17'; ctx.lineWidth=1.5; ctx.stroke()
    // Icon label
    ctx.fillStyle='#0a0e17'; ctx.font='bold 9px Arial'; ctx.textAlign='center'
    ctx.fillText(icon, mx, my+3)
    ctx.textAlign='left'
  }

  // START dot
  ctx.fillStyle='#4ade80'
  ctx.beginPath();ctx.arc(wx(0),wy(0),5,0,Math.PI*2);ctx.fill()
  ctx.font='bold 9px monospace'; ctx.fillStyle='#4ade80'
  ctx.fillText('START',wx(0)+7,wy(0)-5)

  // Bot arrow
  const bx=wx(MAP.x), by=wy(MAP.y)
  const rot=MAP.heading*Math.PI/180, sz=9
  ctx.save(); ctx.translate(bx,by); ctx.rotate(rot)
  ctx.beginPath()
  ctx.moveTo(0,-sz*1.8); ctx.lineTo(-sz*0.9,sz*0.8)
  ctx.lineTo(0,sz*0.2);  ctx.lineTo(sz*0.9,sz*0.8)
  ctx.closePath()
  ctx.fillStyle='#f87171'
  ctx.shadowColor='rgba(248,113,113,0.6)'; ctx.shadowBlur=8
  ctx.fill(); ctx.shadowBlur=0; ctx.restore()

  // Info box
  const boxW=172,boxH=80
  ctx.fillStyle='rgba(10,14,23,0.85)'; ctx.strokeStyle='#1e2d4a'; ctx.lineWidth=1
  roundRect(ctx,6,6,boxW,boxH,6); ctx.fill(); ctx.stroke()
  ctx.fillStyle='#7a8aaa'; ctx.font='10px monospace'
  ctx.fillText(`X:   ${MAP.x.toFixed(1).padStart(7)}`,14,23)
  ctx.fillText(`Y:   ${MAP.y.toFixed(1).padStart(7)}`,14,37)
  ctx.fillText(`HDG: ${MAP.heading.toFixed(0).padStart(5)}°`,14,51)
  const gasColors=['#4ade80','#facc15','#f87171']
  const gasLabels=['GAS: SAFE','GAS: WARN','GAS: CRIT']
  ctx.fillStyle=gasColors[currentGas]; ctx.font='bold 9px monospace'
  ctx.fillText(gasLabels[currentGas],14,67)
  ctx.fillStyle=mpuConnected?'#4ade80':'#f87171'
  ctx.beginPath();ctx.arc(boxW-12,14,4,0,Math.PI*2);ctx.fill()
  ctx.fillStyle=currentStateNum===0?'#556080':'#4f8cff'
  ctx.font='bold 10px monospace'
  ctx.fillText(STATE_NAMES[currentStateNum]||'?',boxW-52,67)

  // Legend strip
  ctx.font='8px monospace'; ctx.textAlign='center'
  const legendItems=[
    ['── SAFE','#4f8cff'],
    ['── WARN','#facc15'],
    ['── CRIT','#f87171'],
    ['● WARN','#facc15'],
    ['● CRIT','#f87171']
  ]
  legendItems.forEach(([lbl,col],i) => {
    ctx.fillStyle=col
    ctx.fillText(lbl, W/2 - 130 + i*66, H-5)
  })
  ctx.textAlign='left'

  // Scale bar
  const barPxLen=gridStep*scale
  if(barPxLen>10 && barPxLen<W*0.4){
    const bx0=W-barPxLen-10, by0=H-20
    ctx.strokeStyle='#4f8cff'; ctx.lineWidth=2
    ctx.beginPath();ctx.moveTo(bx0,by0);ctx.lineTo(bx0+barPxLen,by0);ctx.stroke()
    ctx.beginPath();ctx.moveTo(bx0,by0-4);ctx.lineTo(bx0,by0+4);ctx.stroke()
    ctx.beginPath();ctx.moveTo(bx0+barPxLen,by0-4);ctx.lineTo(bx0+barPxLen,by0+4);ctx.stroke()
    ctx.fillStyle='#4f8cff'; ctx.font='9px monospace'; ctx.textAlign='center'
    ctx.fillText(gridStep.toFixed(0)+' u', bx0+barPxLen/2, by0-6)
    ctx.textAlign='left'
  }

  // Draw gas graphs if panel is open
  drawGasGraph()
}

function roundRect(ctx,x,y,w,h,r){
  ctx.beginPath()
  ctx.moveTo(x+r,y);ctx.lineTo(x+w-r,y);ctx.arcTo(x+w,y,x+w,y+r,r)
  ctx.lineTo(x+w,y+h-r);ctx.arcTo(x+w,y+h,x+w-r,y+h,r)
  ctx.lineTo(x+r,y+h);ctx.arcTo(x,y+h,x,y+h-r,r)
  ctx.lineTo(x,y+r);ctx.arcTo(x,y,x+r,y,r)
  ctx.closePath()
}

function resetMap(){ MAP.reset() }
function animLoop(){ drawMap(); requestAnimationFrame(animLoop) }
window.addEventListener('load',function(){ resizeMapCanvas(); animLoop() })
</script>
</head>

<body>
<div class="dashboard">

  <div class="camera">
    <img id="camStream" src="http://192.168.4.2/stream" onerror="scheduleReconnect()">
  </div>

  <div class="map" id="mapDiv">
    <canvas id="mapCanvas"></canvas>
    <div id="mapOverlay">
      <button onclick="resetMap()">RESET MAP</button>
    </div>
  </div>

  <div class="bottom">
    <div class="controls">
      <div class="dpad">
        <div class="empty"></div>
        <button id="btnF" class="dir" onmousedown="hold('forward',this)" onmouseup="stop()" onmouseleave="stop()" ontouchstart="hold('forward',this)" ontouchend="stop()">&#9650;</button>
        <div class="empty"></div>
        <button id="btnL" class="dir" onmousedown="hold('right',this)" onmouseup="stop()" onmouseleave="stop()" ontouchstart="hold('right',this)" ontouchend="stop()">&#9664;</button>
        <button class="stop-btn" onmousedown="stop()" ontouchstart="stop()">STOP</button>
        <button id="btnR" class="dir" onmousedown="hold('left',this)" onmouseup="stop()" onmouseleave="stop()" ontouchstart="hold('left',this)" ontouchend="stop()">&#9654;</button>
        <div class="empty"></div>
        <button id="btnB" class="dir" onmousedown="hold('back',this)" onmouseup="stop()" onmouseleave="stop()" ontouchstart="hold('back',this)" ontouchend="stop()">&#9660;</button>
        <div class="empty"></div>
      </div>
    </div>

    <div class="mode">
      <button id="manualBtn" onclick="setManual()">Manual Mode</button>
      <button id="autoBtn"   onclick="setAuto()">Automatic Mode</button>
    </div>

    <div class="mq1">
      <div class="mq-title">CO | MQ9 (3.3V)</div>
      <div class="mq-ppm" id="co-ppm">--</div>
      <div class="mq-unit">ppm</div>
      <div class="mq-status" id="co-status">--</div>
    </div>
    <div class="mq2">
      <div class="mq-title">LPG | MQ9 (5V)</div>
      <div class="mq-ppm" id="lpg-ppm">--</div>
      <div class="mq-unit">ppm</div>
      <div class="mq-status" id="lpg-status">--</div>
    </div>

    <div class="buttonbox">
      <button id="graphBtn" onclick="toggleGraph()" style="width:140px;font-size:13px;letter-spacing:0.5px;">&#128200; GAS GRAPH</button>
    </div>
  </div>
</div>

<!-- Gas graph floating panel -->
<div id="gasPanel">
  <button class="close-btn" onclick="toggleGraph()">&#10005; CLOSE</button>
  <div class="graph-label" style="color:#4f8cff;">CO (ppm)</div>
  <canvas id="coGraph"  width="338" height="80" style="display:block;background:#080c14;border-radius:6px;margin-bottom:10px;"></canvas>
  <div class="graph-label" style="color:#f87171;">LPG (ppm)</div>
  <canvas id="lpgGraph" width="338" height="80" style="display:block;background:#080c14;border-radius:6px;"></canvas>
</div>

</body>
</html>
)rawliteral";


// ================= SERVER =================
void handleRoot(){ server.send(200,"text/html",page); }

void setup(){
  pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT);
  pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
  pinMode(p3v3,OUTPUT);
  ledcAttach(ENA,1000,8); ledcAttach(ENB,1000,8);

  pinMode(trigF,OUTPUT); pinMode(echoF,INPUT);
  pinMode(trigB,OUTPUT); pinMode(echoB,INPUT);
  pinMode(irLeft,INPUT); pinMode(irRight,INPUT);
  pinMode(MQ9_LPG,INPUT); pinMode(MQ9_CO,INPUT);

  // Buzzer — untouched exactly as before
  ledcAttach(BUZZER_PIN,2000,8);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, HIGH);

  // I2C: SDA=23, SCL=22
  Wire.begin(23,22);
  Wire.setClock(400000);

  mpu_write(0x6B,0x00);
  mpu_write(0x1A,0x03);
  mpu_write(0x1B,0x00);
  mpu_write(0x1C,0x00);

  Serial.begin(115200);
  Serial.println("Robot Ready");

  calibrateMPU();
  buzzerReady=true;

  WiFi.softAP(ssid,password);

  server.on("/",handleRoot);
  server.on("/forward",   [](){ forward();   server.send(200); });
  server.on("/back",      [](){ backward();  server.send(200); });
  server.on("/left",      [](){ left();      server.send(200); });
  server.on("/right",     [](){ right();     server.send(200); });
  server.on("/stop",      [](){ stopBot();   server.send(200); });
  server.on("/setManual", [](){ autoMode=false; autoPhase=AP_SENSE; stopBot(); server.send(200); });
  server.on("/setAuto",   [](){ autoMode=true;  autoPhase=AP_SENSE; server.send(200); });

  server.on("/state",[](){
    int gasLevel = max(g_co_alert, g_lpg_alert);
    String json = "{\"s\":";
    json += String(botMoveState);
    json += ",\"yaw\":";
    json += String(mpuYaw,2);
    json += ",\"g\":";
    json += String(gasLevel);
    json += "}";
    server.send(200,"application/json",json);
  });

  server.on("/gas",[](){
    String json="{";
    json+="\"co\":"        +String(g_co,   1)+",";
    json+="\"co_alert\":"  +String(g_co_alert)+",";
    json+="\"lpg\":"       +String(g_lpg,  1)+",";
    json+="\"lpg_alert\":" +String(g_lpg_alert);
    json+="}";
    server.send(200,"application/json",json);
  });

  server.begin();
}

void loop(){
  digitalWrite(p3v3,HIGH);
  server.handleClient();
  updateMPU();
  readGas();
  updateBuzzer();
  if(autoMode) runAutoTick();
}