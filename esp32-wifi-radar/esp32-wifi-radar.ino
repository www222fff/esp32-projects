#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <math.h>
#include "esp_wifi.h"
#include "ping/ping_sock.h"
#include "lwip/inet.h"

// ==================== Configuration & State ====================
static const char* AP_SSID = "ESP32-S3-Radar";
static const byte DNS_PORT = 53;

WebServer server(80);
DNSServer dnsServer;
Preferences prefs;

enum LedMode : uint8_t {
  LED_MODE_RADAR   = 0,
  LED_MODE_SOLID   = 1,
  LED_MODE_RAINBOW = 2,
  LED_MODE_BREATHE = 3,
  LED_MODE_STROBE  = 4,
  LED_MODE_OFF     = 5
};

// Persistent settings
String wifiSsid = "";
String wifiPass = "";
uint8_t rgbPin = 48;          // ESP32-S3 DevKitC-1 v1.0/N16R8 usually GPIO48; v1.1 uses GPIO38
float motionThreshold = 12.0f;
LedMode ledMode = LED_MODE_RADAR;
uint8_t solidR = 0, solidG = 220, solidB = 255;
uint8_t ledBrightness = 80;   // 0..255

// Runtime Wi-Fi state
bool isStaConnected = false;
bool apActive = false;
esp_ping_handle_t pingHandle = nullptr;
IPAddress currentPingTarget(0, 0, 0, 0);

// CSI shared state (protected by spinlock)
portMUX_TYPE csiMux = portMUX_INITIALIZER_UNLOCKED;
static const int SPEC_BINS = 32;
static const int HIST_LEN  = 60;

volatile float g_motionScore = 0.0f;
volatile float g_rawEnergy   = 0.0f;
volatile float g_peakScore   = 0.0f;
volatile int8_t g_lastRssi   = -100;
volatile uint32_t g_pktTotal = 0;
volatile uint32_t g_pktRate  = 0;
volatile bool g_motionDetected = false;
volatile uint32_t g_lastMotionMs = 0;
volatile bool g_recalibrate = true;

float g_baseline[SPEC_BINS] = {0};
float g_spectrum[SPEC_BINS] = {0};
bool g_baselineInit = false;

float g_history[HIST_LEN] = {0};
int g_histIdx = 0;

uint8_t g_targetMac[6] = {0};
volatile bool g_targetMacValid = false;

// ==================== Helpers ====================
static void hsvToRgb(uint16_t h, uint8_t s, uint8_t v, uint8_t &r, uint8_t &g, uint8_t &b) {
  h %= 360;
  float hf = h / 60.0f;
  int i = (int)hf;
  float f = hf - i;
  float sf = s / 255.0f;
  float vf = v / 255.0f;
  float p = vf * (1.0f - sf);
  float q = vf * (1.0f - sf * f);
  float t = vf * (1.0f - sf * (1.0f - f));
  float rf = 0, gf = 0, bf = 0;
  switch (i) {
    case 0: rf = vf; gf = t;  bf = p;  break;
    case 1: rf = q;  gf = vf; bf = p;  break;
    case 2: rf = p;  gf = vf; bf = t;  break;
    case 3: rf = p;  gf = q;  bf = vf; break;
    case 4: rf = t;  gf = p;  bf = vf; break;
    default: rf = vf; gf = p; bf = q;  break;
  }
  r = (uint8_t)(rf * 255.0f);
  g = (uint8_t)(gf * 255.0f);
  b = (uint8_t)(bf * 255.0f);
}

static void setBoardRgb(uint8_t r, uint8_t g, uint8_t b) {
  rgbLedWrite(rgbPin, r, g, b);
}

static void stopPing() {
  if (pingHandle) {
    esp_ping_stop(pingHandle);
    esp_ping_delete_session(pingHandle);
    pingHandle = nullptr;
    currentPingTarget = IPAddress(0, 0, 0, 0);
  }
}

static void startPing(IPAddress ip, uint32_t intervalMs = 45) {
  if (ip == IPAddress(0, 0, 0, 0)) return;
  if (pingHandle && currentPingTarget == ip) return;
  stopPing();

  esp_ping_config_t cfg = ESP_PING_DEFAULT_CONFIG();
  ip_addr_t target;
  memset(&target, 0, sizeof(target));
  IP_ADDR4(&target, ip[0], ip[1], ip[2], ip[3]);
  cfg.target_addr = target;
  cfg.count = ESP_PING_COUNT_INFINITE;
  cfg.interval_ms = intervalMs;
  cfg.timeout_ms = 500;
  cfg.data_size = 16;

  esp_ping_callbacks_t cbs;
  memset(&cbs, 0, sizeof(cbs));

  if (esp_ping_new_session(&cfg, &cbs, &pingHandle) == ESP_OK) {
    if (esp_ping_start(pingHandle) == ESP_OK) {
      currentPingTarget = ip;
      Serial.printf("[PING] Started -> %s (%lu ms)\n", ip.toString().c_str(), (unsigned long)intervalMs);
    } else {
      esp_ping_delete_session(pingHandle);
      pingHandle = nullptr;
    }
  }
}

// ==================== Wi-Fi CSI Callback ====================
static void wifiCsiCallback(void *ctx, wifi_csi_info_t *info) {
  if (!info || !info->buf || info->len < 64) return;

  // Source MAC lock so we measure a single consistent radio path
  if (g_targetMacValid) {
    if (memcmp(info->mac, g_targetMac, 6) != 0) return;
  } else {
    // Wait until a valid MAC is locked (or latch strong packet in AP mode)
    if (info->rx_ctrl.rssi < -78) return;
  }

  const int totalSub = info->len / 2;
  const int startIdx = info->first_word_invalid ? 6 : 4;
  const int endIdx   = min(totalSub - 4, 60);
  if (endIdx <= startIdx + 8) return;

  // Sample SPEC_BINS evenly across active subcarriers, skipping DC region around middle
  float amps[SPEC_BINS];
  int validCount = 0;
  float sumAmp = 0.0f;

  for (int b = 0; b < SPEC_BINS; b++) {
    int idx = startIdx + (b * (endIdx - startIdx)) / SPEC_BINS;
    // Avoid null DC subcarrier around index 32 on 64-subcarrier frames
    if (totalSub == 64 && idx == 32) idx = 33;
    int8_t imag = info->buf[2 * idx];
    int8_t real = info->buf[2 * idx + 1];
    float a = sqrtf((float)(imag * imag + real * real));
    amps[b] = a;
    if (a > 1.0f) {
      sumAmp += a;
      validCount++;
    }
  }

  if (validCount < 12) return;
  float meanAmp = sumAmp / (float)validCount;
  if (meanAmp < 2.5f) return;

  float norm[SPEC_BINS];
  for (int b = 0; b < SPEC_BINS; b++) {
    norm[b] = amps[b] / meanAmp;
  }

  portENTER_CRITICAL(&csiMux);

  g_pktTotal++;
  g_lastRssi = info->rx_ctrl.rssi;

  if (!g_baselineInit || g_recalibrate) {
    for (int b = 0; b < SPEC_BINS; b++) {
      g_baseline[b] = norm[b];
      g_spectrum[b] = norm[b];
    }
    g_baselineInit = true;
    g_recalibrate = false;
    g_motionScore = 0.0f;
    g_rawEnergy = 0.0f;
    g_peakScore = 0.0f;
    g_motionDetected = false;
    portEXIT_CRITICAL(&csiMux);
    return;
  }

  float diffSum = 0.0f;
  for (int b = 0; b < SPEC_BINS; b++) {
    float d = fabsf(norm[b] - g_baseline[b]);
    diffSum += d;
    g_spectrum[b] = g_spectrum[b] * 0.55f + norm[b] * 0.45f;
  }

  // Scale to intuitive 0..100 range
  float rawScore = (diffSum / (float)SPEC_BINS) * 140.0f;
  if (rawScore > 100.0f) rawScore = 100.0f;

  // Adaptive EMA baseline: tracks slow drift when calm, holds steady during motion
  float alpha = (rawScore < motionThreshold) ? 0.06f : 0.012f;
  for (int b = 0; b < SPEC_BINS; b++) {
    g_baseline[b] = g_baseline[b] * (1.0f - alpha) + norm[b] * alpha;
  }

  g_rawEnergy = rawScore;
  g_motionScore = g_motionScore * 0.72f + rawScore * 0.28f;
  if (g_motionScore > g_peakScore) {
    g_peakScore = g_motionScore;
  }

  uint32_t now = millis();
  if (g_motionScore >= motionThreshold) {
    g_motionDetected = true;
    g_lastMotionMs = now;
  } else if (now - g_lastMotionMs > 1800) {
    g_motionDetected = false;
  }

  portEXIT_CRITICAL(&csiMux);
}

static void setupCsi() {
  esp_wifi_set_ps(WIFI_PS_NONE);

  wifi_csi_config_t cfg = {
    .lltf_en           = true,
    .htltf_en          = true,
    .stbc_htltf2_en    = true,
    .ltf_merge_en      = true,
    .channel_filter_en = true,
    .manu_scale        = false,
    .shift             = 0,
    .dump_ack_en       = false,
  };
  ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_csi_config(&cfg));
  ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_csi_rx_cb(wifiCsiCallback, nullptr));
  ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_csi(true));
  Serial.println("[CSI] Wi-Fi CSI capture enabled!");
}

static void updateTargetMac() {
  if (isStaConnected) {
    uint8_t *bssid = WiFi.BSSID();
    if (bssid) {
      portENTER_CRITICAL(&csiMux);
      if (!g_targetMacValid || memcmp(g_targetMac, bssid, 6) != 0) {
        memcpy(g_targetMac, bssid, 6);
        g_targetMacValid = true;
        g_recalibrate = true;
      }
      portEXIT_CRITICAL(&csiMux);
    }
    startPing(WiFi.gatewayIP(), 40);
  } else if (apActive) {
    wifi_sta_list_t staList;
    if (esp_wifi_ap_get_sta_list(&staList) == ESP_OK && staList.num > 0) {
      portENTER_CRITICAL(&csiMux);
      if (!g_targetMacValid || memcmp(g_targetMac, staList.sta[0].mac, 6) != 0) {
        memcpy(g_targetMac, staList.sta[0].mac, 6);
        g_targetMacValid = true;
        g_recalibrate = true;
      }
      portEXIT_CRITICAL(&csiMux);
    } else {
      portENTER_CRITICAL(&csiMux);
      g_targetMacValid = false;
      portEXIT_CRITICAL(&csiMux);
    }
  }
}

// ==================== Web UI (Embedded Self-Contained HTML) ====================
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>ESP32-S3 Wi-Fi 隔空雷达</title>
<style>
  :root{
    --bg:#060a14;--card:#0e1628;--border:#1d2b48;--text:#e6f0ff;--muted:#7b8fb5;
    --cyan:#00f0ff;--green:#00e68a;--amber:#ffb020;--red:#ff3358;
  }
  *{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent;}
  body{
    font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;
    background:radial-gradient(circle at top,#0d1b36 0%,var(--bg) 60%);
    color:var(--text);min-height:100vh;padding:14px 12px 40px;
  }
  .wrap{max-width:540px;margin:0 auto;display:flex;flex-direction:column;gap:12px;}
  header{display:flex;align-items:center;justify-content:space-between;padding:4px 2px;}
  .brand{display:flex;align-items:center;gap:10px;}
  .dot{width:11px;height:11px;border-radius:50%;background:var(--green);box-shadow:0 0 12px var(--green);transition:.2s;}
  .dot.alert{background:var(--red);box-shadow:0 0 16px var(--red);animation:pulse .5s infinite alternate;}
  @keyframes pulse{from{transform:scale(1)}to{transform:scale(1.35)}}
  h1{font-size:18px;letter-spacing:.5px;}
  .sub{font-size:11px;color:var(--muted);}
  .pill{font-size:11px;padding:4px 9px;border-radius:999px;background:#11203d;border:1px solid var(--border);color:var(--cyan);}
  .card{
    background:rgba(14,22,40,.92);border:1px solid var(--border);border-radius:16px;
    padding:14px;box-shadow:0 8px 28px rgba(0,0,0,.35);
  }
  .card-title{display:flex;align-items:center;justify-content:space-between;margin-bottom:10px;font-size:13px;font-weight:600;color:#b8c9e8;}
  .radar-box{position:relative;display:flex;flex-direction:column;align-items:center;}
  #radarCanvas{width:240px;height:240px;max-width:100%;}
  .status-banner{
    margin-top:8px;padding:8px 18px;border-radius:999px;font-size:15px;font-weight:700;letter-spacing:1px;
    background:rgba(0,230,138,.12);border:1px solid rgba(0,230,138,.4);color:var(--green);transition:.2s;
  }
  .status-banner.alert{
    background:rgba(255,51,88,.18);border-color:rgba(255,51,88,.7);color:#ff6b84;
    box-shadow:0 0 22px rgba(255,51,88,.35);
  }
  .stats{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-top:12px;width:100%;}
  .stat{background:#091020;border:1px solid #16223b;border-radius:10px;padding:8px 6px;text-align:center;}
  .stat .v{font-size:16px;font-weight:700;color:var(--cyan);font-variant-numeric:tabular-nums;}
  .stat .k{font-size:10px;color:var(--muted);margin-top:2px;}
  canvas.chart{width:100%;height:115px;background:#080e1c;border:1px solid #16223b;border-radius:10px;display:block;}
  canvas.spec{width:100%;height:68px;background:#080e1c;border:1px solid #16223b;border-radius:10px;display:block;margin-top:8px;}
  .row{display:flex;align-items:center;justify-content:space-between;gap:10px;margin-top:10px;}
  .row label{font-size:12px;color:#b8c9e8;white-space:nowrap;}
  input[type=range]{flex:1;accent-color:var(--cyan);}
  .btn-row{display:flex;flex-wrap:wrap;gap:8px;margin-top:10px;}
  button{
    flex:1;min-width:82px;padding:9px 10px;border-radius:10px;border:1px solid var(--border);
    background:#12203b;color:var(--text);font-size:12px;font-weight:600;cursor:pointer;transition:.15s;
  }
  button:active{transform:scale(.97);}
  button.active{background:linear-gradient(135deg,#00a8c8,#0066ff);border-color:#38d9ff;color:#fff;}
  button.danger{background:#2d1220;border-color:#66223b;color:#ff8ea1;}
  .color-wrap{display:flex;align-items:center;gap:10px;margin-top:10px;}
  input[type=color]{width:46px;height:36px;border:none;border-radius:8px;background:none;cursor:pointer;}
  input[type=text],input[type=password],select{
    width:100%;padding:9px 11px;border-radius:10px;border:1px solid var(--border);
    background:#080e1c;color:var(--text);font-size:13px;margin-top:6px;
  }
  .hint{font-size:11px;color:var(--muted);margin-top:8px;line-height:1.5;}
  .badge-small{font-size:11px;color:var(--cyan);}
</style>
</head>
<body>
<div class="wrap">
  <header>
    <div class="brand">
      <div id="topDot" class="dot"></div>
      <div>
        <h1>ESP32-S3 Wi-Fi 隔空雷达</h1>
        <div class="sub" id="netInfo">正在连接传感器...</div>
      </div>
    </div>
    <span class="pill" id="modeBadge">CSI READY</span>
  </header>

  <section class="card">
    <div class="card-title">
      <span>📡 实时空间波动雷达</span>
      <span class="badge-small" id="pktRate">0 pkt/s</span>
    </div>
    <div class="radar-box">
      <canvas id="radarCanvas" width="480" height="480"></canvas>
      <div id="statusBanner" class="status-banner">环境静止</div>
      <div class="stats">
        <div class="stat"><div class="v" id="vScore">0.0</div><div class="k">扰动指数</div></div>
        <div class="stat"><div class="v" id="vPeak">0.0</div><div class="k">峰值</div></div>
        <div class="stat"><div class="v" id="vThresh">12.0</div><div class="k">报警阈值</div></div>
        <div class="stat"><div class="v" id="vRssi">--</div><div class="k">RSSI dBm</div></div>
      </div>
    </div>
  </section>

  <section class="card">
    <div class="card-title">
      <span>📈 实时 CSI 波形 & 子载波频谱</span>
      <button style="flex:0;min-width:auto;padding:4px 10px;font-size:11px;" onclick="calibrate()">重新校准环境</button>
    </div>
    <canvas id="waveCanvas" class="chart" width="900" height="220"></canvas>
    <canvas id="specCanvas" class="spec" width="900" height="130"></canvas>
    <div class="row">
      <label>灵敏度阈值: <b id="threshLabel">12</b></label>
      <input id="threshSlider" type="range" min="3" max="40" step="0.5" value="12" oninput="onThreshInput(this.value)" onchange="saveConfig()">
    </div>
    <div class="hint">💡 阈值越低越灵敏。静止时看“扰动指数”稳定在多少，把阈值设成它的 2 倍左右效果最好！试试在设备和手机/路由器之间挥手。</div>
  </section>

  <section class="card">
    <div class="card-title">
      <span>🎨 板载全彩 RGB 灯控制</span>
      <button style="flex:0;min-width:auto;padding:4px 10px;font-size:11px;" id="pinBtn" onclick="togglePin()">引脚: GPIO 48</button>
    </div>
    <div class="btn-row" id="ledModes">
      <button data-m="0" class="active" onclick="setLedMode(0)">雷达联动</button>
      <button data-m="2" onclick="setLedMode(2)">彩虹流光</button>
      <button data-m="3" onclick="setLedMode(3)">赛博呼吸</button>
      <button data-m="4" onclick="setLedMode(4)">警灯闪烁</button>
      <button data-m="1" onclick="setLedMode(1)">自定义色</button>
      <button data-m="5" onclick="setLedMode(5)">熄灭</button>
    </div>
    <div class="color-wrap">
      <input id="colorPicker" type="color" value="#00dcff" onchange="onColorChange()">
      <label style="font-size:12px;color:#b8c9e8;">亮度</label>
      <input id="brightSlider" type="range" min="5" max="255" value="80" onchange="sendRgb()">
    </div>
    <div class="hint">💡 如果板子上的小灯没亮，点右上角切换 <b>GPIO 48 / GPIO 38</b>（不同版本 S3 开发板 RGB 引脚略有不同）。</div>
  </section>

  <section class="card">
    <div class="card-title">
      <span>📶 连接家庭 2.4G Wi-Fi（可选升级）</span>
      <button style="flex:0;min-width:auto;padding:4px 10px;font-size:11px;" onclick="scanWifi()">扫描 Wi-Fi</button>
    </div>
    <select id="wifiList" onchange="document.getElementById('ssidInput').value=this.value">
      <option value="">-- 点击右上角“扫描 Wi-Fi”或直接输入 --</option>
    </select>
    <input id="ssidInput" type="text" placeholder="输入家里 2.4G Wi-Fi 名称（不支持 5G 频段）">
    <input id="passInput" type="password" placeholder="输入 Wi-Fi 密码">
    <div class="btn-row">
      <button class="active" onclick="saveWifi()">保存并重启联网</button>
      <button class="danger" onclick="forgetWifi()">重置回热点模式</button>
    </div>
    <div class="hint">💡 连入家庭路由器后，ESP32-S3 会每秒 25 次向路由器发探针，把整个客厅/房间变成隔空感应区；且以后可通过 <b>http://esp32-radar.local</b> 访问。</div>
  </section>
</div>

<script>
const radarCv = document.getElementById('radarCanvas');
const rCtx = radarCv.getContext('2d');
const waveCv = document.getElementById('waveCanvas');
const wCtx = waveCv.getContext('2d');
const specCv = document.getElementById('specCanvas');
const sCtx = specCv.getContext('2d');

let state = {
  score: 0, peak: 0, thresh: 12, alert: false, rssi: -60, rate: 0,
  hist: new Array(60).fill(0), spec: new Array(32).fill(1),
  ledMode: 0, rgbPin: 48, brightness: 80, r: 0, g: 220, b: 255
};
let sweepAngle = 0;
let ripples = [];
let lastRippleTs = 0;

function drawRadar(){
  const W = radarCv.width, H = radarCv.height, cx = W/2, cy = H/2, R = W*0.44;
  rCtx.clearRect(0,0,W,H);

  const mainCol = state.alert ? '255,51,88' : (state.score > state.thresh*0.65 ? '255,176,32' : '0,230,138');

  // Rings & crosshair
  rCtx.strokeStyle = `rgba(${mainCol},0.22)`;
  rCtx.lineWidth = 2;
  for(let i=1;i<=4;i++){
    rCtx.beginPath(); rCtx.arc(cx,cy,R*i/4,0,Math.PI*2); rCtx.stroke();
  }
  rCtx.beginPath();
  rCtx.moveTo(cx-R,cy); rCtx.lineTo(cx+R,cy);
  rCtx.moveTo(cx,cy-R); rCtx.lineTo(cx,cy+R);
  rCtx.stroke();

  // Sweep gradient wedge
  sweepAngle = (sweepAngle + 0.045) % (Math.PI*2);
  for(let a=0;a<24;a++){
    const ang = sweepAngle - a*0.032;
    const alpha = (1 - a/24) * 0.28;
    rCtx.beginPath();
    rCtx.moveTo(cx,cy);
    rCtx.arc(cx,cy,R,ang-0.035,ang);
    rCtx.closePath();
    rCtx.fillStyle = `rgba(${mainCol},${alpha})`;
    rCtx.fill();
  }

  // Spawn ripples based on motion energy
  const now = performance.now();
  const interval = state.alert ? 260 : 900;
  if(now - lastRippleTs > interval && state.score > 1.5){
    ripples.push({r: 12, alpha: Math.min(1, 0.35 + state.score/35), col: mainCol});
    lastRippleTs = now;
  }
  for(let i=ripples.length-1;i>=0;i--){
    const rp = ripples[i];
    rp.r += state.alert ? 5.2 : 2.6;
    rp.alpha -= 0.014;
    if(rp.alpha <= 0 || rp.r > R){ ripples.splice(i,1); continue; }
    rCtx.beginPath();
    rCtx.arc(cx,cy,rp.r,0,Math.PI*2);
    rCtx.strokeStyle = `rgba(${rp.col},${rp.alpha})`;
    rCtx.lineWidth = state.alert ? 5 : 3;
    rCtx.stroke();
  }

  // Core energy orb
  const orbR = Math.min(R*0.65, 16 + state.score * 2.2);
  const grad = rCtx.createRadialGradient(cx,cy,4,cx,cy,orbR);
  grad.addColorStop(0,`rgba(${mainCol},0.9)`);
  grad.addColorStop(1,`rgba(${mainCol},0)`);
  rCtx.fillStyle = grad;
  rCtx.beginPath(); rCtx.arc(cx,cy,orbR,0,Math.PI*2); rCtx.fill();

  // Center dot
  rCtx.fillStyle = `rgb(${mainCol})`;
  rCtx.beginPath(); rCtx.arc(cx,cy,7,0,Math.PI*2); rCtx.fill();

  requestAnimationFrame(drawRadar);
}

function drawWave(){
  const W = waveCv.width, H = waveCv.height;
  wCtx.clearRect(0,0,W,H);
  const maxVal = Math.max(40, state.thresh * 2.2, ...state.hist);

  // Threshold dashed line
  const ty = H - (state.thresh / maxVal) * (H - 20) - 10;
  wCtx.save();
  wCtx.setLineDash([8,6]);
  wCtx.strokeStyle = 'rgba(255,51,88,0.75)';
  wCtx.lineWidth = 2;
  wCtx.beginPath(); wCtx.moveTo(0,ty); wCtx.lineTo(W,ty); wCtx.stroke();
  wCtx.restore();

  // Area & line
  const col = state.alert ? '#ff3358' : '#00f0ff';
  wCtx.beginPath();
  state.hist.forEach((v,i)=>{
    const x = (i/(state.hist.length-1))*W;
    const y = H - (v/maxVal)*(H-20) - 10;
    if(i===0) wCtx.moveTo(x,y); else wCtx.lineTo(x,y);
  });
  wCtx.strokeStyle = col;
  wCtx.lineWidth = 4;
  wCtx.stroke();

  wCtx.lineTo(W,H); wCtx.lineTo(0,H); wCtx.closePath();
  const g = wCtx.createLinearGradient(0,0,0,H);
  g.addColorStop(0, state.alert ? 'rgba(255,51,88,0.35)' : 'rgba(0,240,255,0.30)');
  g.addColorStop(1, 'rgba(0,0,0,0)');
  wCtx.fillStyle = g;
  wCtx.fill();
}

function drawSpec(){
  const W = specCv.width, H = specCv.height;
  sCtx.clearRect(0,0,W,H);
  const n = state.spec.length;
  const bw = W / n;
  for(let i=0;i<n;i++){
    const v = Math.min(2.2, state.spec[i]);
    const bh = (v / 2.2) * (H - 14);
    sCtx.fillStyle = state.alert ? '#ff4d6d' : `hsl(${185 + i*2},95%,55%)`;
    sCtx.fillRect(i*bw + 3, H - bh, bw - 6, bh);
  }
}

let firstLoad = true;
async function poll(){
  try{
    const res = await fetch('/api/csi', {cache:'no-store'});
    const d = await res.json();
    state.score = d.score;
    state.peak = d.peak;
    state.thresh = d.thresh;
    state.alert = d.alert;
    state.rssi = d.rssi;
    state.rate = d.rate;
    state.hist = d.hist;
    state.spec = d.spec;
    state.ledMode = d.ledMode;
    state.rgbPin = d.rgbPin;

    document.getElementById('vScore').textContent = d.score.toFixed(1);
    document.getElementById('vPeak').textContent = d.peak.toFixed(1);
    document.getElementById('vThresh').textContent = d.thresh.toFixed(1);
    document.getElementById('vRssi').textContent = d.rssi;
    document.getElementById('pktRate').textContent = d.rate + ' pkt/s';
    document.getElementById('netInfo').textContent = d.net;
    document.getElementById('modeBadge').textContent = d.sta ? '家庭 Wi-Fi' : '热点直连';
    document.getElementById('pinBtn').textContent = '引脚: GPIO ' + d.rgbPin;

    const banner = document.getElementById('statusBanner');
    const dot = document.getElementById('topDot');
    if(d.alert){
      banner.textContent = '⚠️ 检测到人体移动！';
      banner.classList.add('alert');
      dot.classList.add('alert');
    } else if(d.rate === 0){
      banner.textContent = '等待 Wi-Fi 信号包...';
      banner.classList.remove('alert');
      dot.classList.remove('alert');
    } else {
      banner.textContent = '✓ 环境静止';
      banner.classList.remove('alert');
      dot.classList.remove('alert');
    }

    if(firstLoad){
      firstLoad = false;
      document.getElementById('threshSlider').value = d.thresh;
      document.getElementById('threshLabel').textContent = d.thresh;
      document.getElementById('brightSlider').value = d.bright;
      highlightLedBtn(d.ledMode);
    }

    drawWave();
    drawSpec();
  }catch(e){}
  setTimeout(poll, 110);
}

function highlightLedBtn(m){
  document.querySelectorAll('#ledModes button').forEach(b=>{
    b.classList.toggle('active', Number(b.dataset.m) === Number(m));
  });
}
function onThreshInput(v){
  document.getElementById('threshLabel').textContent = v;
  state.thresh = parseFloat(v);
}
function saveConfig(){
  const t = document.getElementById('threshSlider').value;
  fetch(`/api/config?thresh=${t}`);
}
function calibrate(){
  fetch('/api/calibrate');
}
function setLedMode(m){
  state.ledMode = m;
  highlightLedBtn(m);
  sendRgb();
}
function onColorChange(){
  state.ledMode = 1;
  highlightLedBtn(1);
  sendRgb();
}
function sendRgb(){
  const hex = document.getElementById('colorPicker').value;
  const r = parseInt(hex.slice(1,3),16);
  const g = parseInt(hex.slice(3,5),16);
  const b = parseInt(hex.slice(5,7),16);
  const br = document.getElementById('brightSlider').value;
  fetch(`/api/rgb?mode=${state.ledMode}&r=${r}&g=${g}&b=${b}&bright=${br}`);
}
function togglePin(){
  const nextPin = (state.rgbPin === 48) ? 38 : 48;
  fetch(`/api/config?pin=${nextPin}`).then(()=>{ state.rgbPin = nextPin; });
}
async function scanWifi(){
  const sel = document.getElementById('wifiList');
  sel.innerHTML = '<option>正在扫描附近 2.4G Wi-Fi...</option>';
  try{
    const res = await fetch('/api/scan');
    const list = await res.json();
    sel.innerHTML = '<option value="">-- 请选择你的 2.4G Wi-Fi --</option>';
    list.forEach(item=>{
      const opt = document.createElement('option');
      opt.value = item.ssid;
      opt.textContent = `${item.ssid} (${item.rssi} dBm)`;
      sel.appendChild(opt);
    });
  }catch(e){
    sel.innerHTML = '<option>扫描失败，请手动输入名称</option>';
  }
}
function saveWifi(){
  const ssid = document.getElementById('ssidInput').value.trim();
  const pass = document.getElementById('passInput').value;
  if(!ssid){ alert('请先输入 Wi-Fi 名称'); return; }
  fetch(`/api/wifi?ssid=${encodeURIComponent(ssid)}&pass=${encodeURIComponent(pass)}`)
    .then(()=>alert('已保存！板子正在重启并连接该 Wi-Fi。连接成功后可访问 http://esp32-radar.local 或在电脑串口查看新 IP。'));
}
function forgetWifi(){
  if(!confirm('确定清除已保存的 Wi-Fi 并重启回热点模式？')) return;
  fetch('/api/reset-wifi').then(()=>alert('已重置！请重新连接热点 ESP32-S3-Radar'));
}

drawRadar();
poll();
</script>
</body>
</html>
)rawliteral";

// ==================== HTTP Handlers ====================
static void handleRoot() {
  // In AP mode, if a browser connects, also ping its IP so CSI fires at high rate!
  if (!isStaConnected && apActive) {
    IPAddress clientIp = server.client().remoteIP();
    if (clientIp[0] == 192 && clientIp[1] == 168 && clientIp[2] == 4) {
      startPing(clientIp, 45);
    }
  }
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

static void handleApiCsi() {
  if (!isStaConnected && apActive && !pingHandle) {
    IPAddress clientIp = server.client().remoteIP();
    if (clientIp[0] == 192 && clientIp[1] == 168 && clientIp[2] == 4) {
      startPing(clientIp, 45);
    }
  }

  float score, peak;
  int8_t rssi;
  uint32_t rate;
  bool alert;
  float specCopy[SPEC_BINS];
  float histCopy[HIST_LEN];
  int hIdx;

  portENTER_CRITICAL(&csiMux);
  score = g_motionScore;
  peak  = g_peakScore;
  rssi  = g_lastRssi;
  rate  = g_pktRate;
  alert = g_motionDetected;
  memcpy(specCopy, g_spectrum, sizeof(specCopy));
  memcpy(histCopy, g_history, sizeof(histCopy));
  hIdx = g_histIdx;
  portEXIT_CRITICAL(&csiMux);

  String json;
  json.reserve(1100);
  json += "{\"score\":";
  json += String(score, 2);
  json += ",\"peak\":";
  json += String(peak, 2);
  json += ",\"thresh\":";
  json += String(motionThreshold, 1);
  json += ",\"alert\":";
  json += alert ? "true" : "false";
  json += ",\"rssi\":";
  json += String(rssi);
  json += ",\"rate\":";
  json += String(rate);
  json += ",\"sta\":";
  json += isStaConnected ? "true" : "false";
  json += ",\"ledMode\":";
  json += String((int)ledMode);
  json += ",\"rgbPin\":";
  json += String(rgbPin);
  json += ",\"bright\":";
  json += String(ledBrightness);
  json += ",\"net\":\"";
  if (isStaConnected) {
    json += wifiSsid + " (" + WiFi.localIP().toString() + ")";
  } else {
    json += String("热点 ") + AP_SSID + " (192.168.4.1)";
  }
  json += "\",\"hist\":[";
  for (int i = 0; i < HIST_LEN; i++) {
    int idx = (hIdx + i) % HIST_LEN;
    if (i > 0) json += ',';
    json += String(histCopy[idx], 1);
  }
  json += "],\"spec\":[";
  for (int i = 0; i < SPEC_BINS; i++) {
    if (i > 0) json += ',';
    json += String(specCopy[i], 2);
  }
  json += "]}";

  server.send(200, "application/json", json);
}

static void handleApiConfig() {
  if (server.hasArg("thresh")) {
    motionThreshold = constrain(server.arg("thresh").toFloat(), 2.0f, 60.0f);
    prefs.putFloat("thresh", motionThreshold);
  }
  if (server.hasArg("pin")) {
    uint8_t newPin = (uint8_t)server.arg("pin").toInt();
    if (newPin == 48 || newPin == 38) {
      // Turn off old pin first
      rgbLedWrite(rgbPin, 0, 0, 0);
      rgbPin = newPin;
      prefs.putUChar("rgbPin", rgbPin);
      Serial.printf("[LED] Switched RGB pin to GPIO %u\n", rgbPin);
    }
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiCalibrate() {
  portENTER_CRITICAL(&csiMux);
  g_recalibrate = true;
  portEXIT_CRITICAL(&csiMux);
  server.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiRgb() {
  if (server.hasArg("mode")) {
    int m = constrain(server.arg("mode").toInt(), 0, 5);
    ledMode = (LedMode)m;
    prefs.putUChar("ledMode", (uint8_t)ledMode);
  }
  if (server.hasArg("r")) solidR = (uint8_t)constrain(server.arg("r").toInt(), 0, 255);
  if (server.hasArg("g")) solidG = (uint8_t)constrain(server.arg("g").toInt(), 0, 255);
  if (server.hasArg("b")) solidB = (uint8_t)constrain(server.arg("b").toInt(), 0, 255);
  if (server.hasArg("bright")) {
    ledBrightness = (uint8_t)constrain(server.arg("bright").toInt(), 5, 255);
    prefs.putUChar("bright", ledBrightness);
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiScan() {
  int n = WiFi.scanNetworks(false, false);
  String json = "[";
  for (int i = 0; i < n && i < 15; i++) {
    if (i > 0) json += ",";
    String s = WiFi.SSID(i);
    s.replace("\"", "\\\"");
    json += "{\"ssid\":\"" + s + "\",\"rssi\":" + String(WiFi.RSSI(i)) + "}";
  }
  json += "]";
  WiFi.scanDelete();
  server.send(200, "application/json", json);
}

static void handleApiWifi() {
  String s = server.arg("ssid");
  String p = server.arg("pass");
  if (s.length() > 0) {
    prefs.putString("ssid", s);
    prefs.putString("pass", p);
    server.send(200, "application/json", "{\"ok\":true}");
    delay(600);
    ESP.restart();
  } else {
    server.send(400, "application/json", "{\"ok\":false}");
  }
}

static void handleApiResetWifi() {
  prefs.remove("ssid");
  prefs.remove("pass");
  server.send(200, "application/json", "{\"ok\":true}");
  delay(600);
  ESP.restart();
}

// ==================== LED Animation Loop ====================
static void updateLed() {
  static uint32_t lastUpdate = 0;
  uint32_t now = millis();
  if (now - lastUpdate < 25) return;
  lastUpdate = now;

  float scale = ledBrightness / 255.0f;

  if (ledMode == LED_MODE_OFF) {
    setBoardRgb(0, 0, 0);
    return;
  }

  if (ledMode == LED_MODE_SOLID) {
    setBoardRgb((uint8_t)(solidR * scale), (uint8_t)(solidG * scale), (uint8_t)(solidB * scale));
    return;
  }

  if (ledMode == LED_MODE_RAINBOW) {
    uint8_t r, g, b;
    hsvToRgb((now / 12) % 360, 255, ledBrightness, r, g, b);
    setBoardRgb(r, g, b);
    return;
  }

  if (ledMode == LED_MODE_BREATHE) {
    float wave = (sinf(now * 0.003f) + 1.0f) * 0.5f;
    float f = (0.08f + 0.92f * wave) * scale;
    setBoardRgb((uint8_t)(solidR * f), (uint8_t)(solidG * f), (uint8_t)(solidB * f));
    return;
  }

  if (ledMode == LED_MODE_STROBE) {
    int phase = (now / 90) % 6;
    if (phase == 0 || phase == 2) {
      setBoardRgb(ledBrightness, 0, 0);
    } else if (phase == 3 || phase == 5) {
      setBoardRgb(0, 0, ledBrightness);
    } else {
      setBoardRgb(0, 0, 0);
    }
    return;
  }

  // LED_MODE_RADAR: calm breathing green -> amber -> pulsing red alert
  float score;
  bool alert;
  portENTER_CRITICAL(&csiMux);
  score = g_motionScore;
  alert = g_motionDetected;
  portEXIT_CRITICAL(&csiMux);

  if (alert) {
    float pulse = (sinf(now * 0.022f) + 1.0f) * 0.5f;
    uint8_t r = (uint8_t)((0.35f + 0.65f * pulse) * ledBrightness);
    setBoardRgb(r, 0, (uint8_t)(r * 0.08f));
  } else if (score > motionThreshold * 0.65f) {
    setBoardRgb(ledBrightness, (uint8_t)(ledBrightness * 0.55f), 0);
  } else {
    float breath = (sinf(now * 0.0025f) + 1.0f) * 0.5f;
    uint8_t g = (uint8_t)((0.12f + 0.55f * breath) * ledBrightness);
    uint8_t b = (uint8_t)(g * 0.35f);
    setBoardRgb(0, g, b);
  }
}

// ==================== Setup & Main Loop ====================
void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n========================================");
  Serial.println("  ESP32-S3 Wi-Fi CSI Radar + RGB Ready  ");
  Serial.println("========================================");

  prefs.begin("wifi-radar", false);
  wifiSsid        = prefs.getString("ssid", "");
  wifiPass        = prefs.getString("pass", "");
  rgbPin          = prefs.getUChar("rgbPin", 48);
  motionThreshold = prefs.getFloat("thresh", 12.0f);
  ledMode         = (LedMode)prefs.getUChar("ledMode", (uint8_t)LED_MODE_RADAR);
  ledBrightness   = prefs.getUChar("bright", 80);

  // Brief startup rainbow flash on configured RGB pin
  for (int h = 0; h < 360; h += 15) {
    uint8_t r, g, b;
    hsvToRgb(h, 255, 70, r, g, b);
    setBoardRgb(r, g, b);
    delay(20);
  }
  setBoardRgb(0, 40, 20);

  // Connect to saved Wi-Fi if present, else start AP hotspot
  if (wifiSsid.length() > 0) {
    Serial.printf("[WiFi] Connecting to %s ...\n", wifiSsid.c_str());
    WiFi.mode(WIFI_STA);
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) {
      delay(250);
      Serial.print(".");
    }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) {
      isStaConnected = true;
      Serial.printf("[WiFi] Connected! IP: http://%s\n", WiFi.localIP().toString().c_str());
      if (MDNS.begin("esp32-radar")) {
        Serial.println("[mDNS] Also available at http://esp32-radar.local");
      }
    } else {
      Serial.println("[WiFi] Connect failed, falling back to AP mode.");
    }
  }

  if (!isStaConnected) {
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(AP_SSID);
    apActive = true;
    dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());
    Serial.printf("[AP] Hotspot started: %s\n", AP_SSID);
    Serial.printf("[AP] Open browser -> http://%s\n", WiFi.softAPIP().toString().c_str());
  }

  setupCsi();
  updateTargetMac();

  // Web routes
  server.on("/", handleRoot);
  server.on("/api/csi", handleApiCsi);
  server.on("/api/config", handleApiConfig);
  server.on("/api/calibrate", handleApiCalibrate);
  server.on("/api/rgb", handleApiRgb);
  server.on("/api/scan", handleApiScan);
  server.on("/api/wifi", handleApiWifi);
  server.on("/api/reset-wifi", handleApiResetWifi);
  // Captive portal redirect for phones joining AP
  server.onNotFound([]() {
    if (!isStaConnected && apActive) {
      server.sendHeader("Location", "http://192.168.4.1/", true);
      server.send(302, "text/plain", "");
    } else {
      server.send(404, "text/plain", "Not Found");
    }
  });

  server.begin();
  Serial.println("[HTTP] Web server started on port 80.");
}

void loop() {
  if (apActive) {
    dnsServer.processNextRequest();
  }
  server.handleClient();
  updateLed();

  // 10 Hz history sampling & peak decay
  static uint32_t lastHistMs = 0;
  uint32_t now = millis();
  if (now - lastHistMs >= 100) {
    lastHistMs = now;
    portENTER_CRITICAL(&csiMux);
    g_history[g_histIdx] = g_motionScore;
    g_histIdx = (g_histIdx + 1) % HIST_LEN;
    g_peakScore *= 0.94f;
    if (g_peakScore < g_motionScore) g_peakScore = g_motionScore;
    portEXIT_CRITICAL(&csiMux);
  }

  // 1 Hz packet rate + target MAC maintenance + serial telemetry
  static uint32_t lastSecMs = 0;
  static uint32_t prevPktTotal = 0;
  if (now - lastSecMs >= 1000) {
    lastSecMs = now;
    updateTargetMac();

    uint32_t total;
    float score;
    int8_t rssi;
    bool alert;
    portENTER_CRITICAL(&csiMux);
    total = g_pktTotal;
    g_pktRate = total - prevPktTotal;
    prevPktTotal = total;
    score = g_motionScore;
    rssi = g_lastRssi;
    alert = g_motionDetected;
    portEXIT_CRITICAL(&csiMux);

    Serial.printf("[CSI] rate=%lu pkt/s | score=%.1f (thresh=%.1f) | rssi=%d dBm | %s\n",
                  (unsigned long)g_pktRate, score, motionThreshold, (int)rssi,
                  alert ? "MOTION!" : "calm");
  }
}
