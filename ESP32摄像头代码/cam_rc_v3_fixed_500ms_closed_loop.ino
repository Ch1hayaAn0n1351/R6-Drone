/*
 * cam_rc_v3_fixed_500ms_closed_loop.ino - R6 ESP32-CAM video + phone RC + TM4C UART bridge
 *
 * Phone RC V3 closed-loop build (paired with TM4C Phone RC v1.3.3):
 *   1) UART RC transmitter is an independent 20 Hz FreeRTOS task.
 *   2) MJPEG is served by a separate TCP server on port 81, so a long-lived
 *      video stream cannot block WebServer control endpoints on port 80.
 *   3) Phone-command lease is 500 ms; stale commands become zero.
 *   4) Camera orientation is corrected in the sensor (vflip + hmirror).
 *   5) Shared RC state is protected between HTTP handlers and the UART task.
 *   6) Serial diagnostics are time-based, not loop-iteration-based.
 *
 * Phone: connect Wi-Fi R6CAM / 12345678, open http://192.168.4.1
 * UART1: ESP32 GPIO14 TX -> TM4C PB0/U1RX; TM4C PB1/U1TX -> ESP32 GPIO13 RX; common GND; 115200 8N1.
 * TM4C: paired Phone RC v1.3.3 closed-loop firmware; flash BOTH ends.
 * Board: AI Thinker ESP32-CAM, OV2640 / OV3660.
 */

#include <WiFi.h>
#include <WebServer.h>
#include "esp_camera.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdlib.h>
#include <limits.h>
#include <atomic>
#include <string.h>

/* ---------------- AP config ---------------- */
#define AP_SSID   "R6CAM"
#define AP_PASS   "12345678"     /* >= 8 chars for WPA2 */

/* ---------------- AI Thinker ESP32-CAM pins ---------------- */
#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    0
#define SIOD_GPIO_NUM   26
#define SIOC_GPIO_NUM   27
#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22
#define FLASH_LED_PIN    4

/* ---------------- RC Link (UART1: GPIO13=RX, GPIO14=TX) ----------------
 * Bidirectional handshake: transmit RC_STATE every 50 ms and receive RC_STATUS.
 * lin  = target linear speed (-58..+58 RPM), turn = differential steering (-100..+100 %).
 * TM4C converts lin/turn into left/right target RPM and runs independent QEI + PI PWM control.
 * Automatically sends zero after 500 ms without new input (TM4C also enforces an independent timeout). */
#define LINK_BAUD        115200
#define NODE_ID          0
#define PROTO_VER        1
#define CMD_RC_STATE     0x90
#define RC_SEND_MS       50       /* 20 Hz UART1 frame rate */
#define RC_INPUT_MS      500      /* 500 ms phone command lease; stale input -> zero */
#define RC_LIN_MAX       58
#define SOF0             0xA5
#define SOF1             0x5A

/* Camera orientation verified by user. */
#define CAM_VFLIP        0
#define CAM_HMIRROR      1

/* MJPEG has its own TCP port so WebServer control requests stay responsive. */
#define MJPEG_PORT       81
#define SNAPSHOT_PORT    82
#define MJPEG_FRAME_MS   60       /* target about 16 fps; actual rate is link-limited */
#define STREAM_LINE_TIMEOUT_MS 1500
#define STREAM_WRITE_TIMEOUT_MS 1500
#define JPEG_BUFFER_CAP  (160U * 1024U)

#define CMD_RC_CONTROL 0x91
#define REPLY_RC_STATUS 0x92
#define OP_ARM 1
#define OP_DISARM 2
#define OP_ESTOP 3
#define OP_RESET_ESTOP 4
#define OP_STATUS 5
#define REMOTE_ARMED 0x01u
#define REMOTE_ESTOP 0x02u
#define REMOTE_MOTION_ALLOWED 0x04u
#define REMOTE_NEUTRAL 0x10u
#define REMOTE_CL_CAPABLE 0x20u  /* TM4C confirms this RC path supports PI closed-loop */
#define REMOTE_CL_ACTIVE  0x40u  /* TM4C confirms RC is currently armed in PI mode */
#define TM4C_FAULT_ESTOP 0x0800u
static int16_t g_rcLin=0,g_rcTurn=0;
static uint32_t g_rcLastCmd=0,g_rcSent=0,g_rcTxErrors=0;
static uint16_t g_rcSeq=0;
static portMUX_TYPE g_rcMux=portMUX_INITIALIZER_UNLOCKED;
// Protected by g_rcMux: HTTP/task snapshots. Only link task owns UART/parser.
static uint32_t g_session=0,g_owner=0,g_ownerLast=0,g_webSeq=0;
static uint32_t g_remoteEpoch=0,g_remoteMs=0,g_faults=0,g_rxErrors=0;
static uint8_t g_remoteFlags=0,g_remoteResult=0,g_remoteOp=0,g_pending=0;
static bool g_haveRemote=false,g_linkTaskOk=false;
static uint16_t g_ackSeq=0;
static uint32_t g_requestGeneration=0;
static uint8_t g_waitOp=0;
static uint16_t g_waitSeq=0;
static uint32_t g_waitMs=0;
static bool g_controlWaiting=false;

/* All helpers ending in _locked require g_rcMux. */
static bool remote_online_locked(uint32_t now) {
 return g_haveRemote && (uint32_t)(now-g_remoteMs)<700u;
}
static bool remote_motion_locked(uint32_t now) {
 return remote_online_locked(now) && (g_remoteFlags & REMOTE_ARMED) &&
        (g_remoteFlags & REMOTE_MOTION_ALLOWED) &&
        (g_remoteFlags & REMOTE_CL_CAPABLE) && (g_remoteFlags & REMOTE_CL_ACTIVE) &&
        !(g_remoteFlags & REMOTE_ESTOP) && g_faults==0u;
}
static bool remote_arm_locked(uint32_t now) {
 return remote_online_locked(now) && (g_remoteFlags & REMOTE_MOTION_ALLOWED) &&
        (g_remoteFlags & REMOTE_NEUTRAL) && (g_remoteFlags & REMOTE_CL_CAPABLE) &&
        !(g_remoteFlags & REMOTE_ESTOP) && g_faults==0u;
}
static bool remote_reset_locked(uint32_t now) {
 return remote_online_locked(now) && !(g_remoteFlags & REMOTE_ARMED) &&
        (g_remoteFlags & REMOTE_ESTOP) && g_faults==TM4C_FAULT_ESTOP;
}


/* ---------------- capture config (verified on this board) ---------------- */
#define CAM_XCLK_HZ       20000000
#define CAM_FB_COUNT      2
#define CAM_GRAB_MODE     CAMERA_GRAB_LATEST
#define CAM_FRAMESIZE     FRAMESIZE_VGA     /* 640x480; use QVGA for more speed */
#define CAM_JPEG_QUALITY  12

static WebServer         server(80);
static WiFiServer        streamServer(MJPEG_PORT);
static WiFiServer        snapshotServer(SNAPSHOT_PORT);
static bool g_camOk = false;
static bool g_mjpegOk = false;
static SemaphoreHandle_t g_lock;
static uint8_t          *g_jpg            = nullptr;   /* latest JPEG, PSRAM */
static size_t            g_jpgLen         = 0;
static size_t            g_jpgCap         = 0;
static uint8_t          *g_scratch        = nullptr;   /* /jpg copy buffer */
static size_t            g_scratchCap     = 0;
static uint8_t          *g_streamScratch  = nullptr;   /* independent MJPEG copy buffer */
static size_t            g_streamScratchCap = 0;
static std::atomic<uint32_t> g_frames         = 0;
static std::atomic<uint32_t> g_fps            = 0;
static std::atomic<uint32_t> g_streams        = 0;

static const char *kBoundary = "r6frame";

static bool camera_init(void)
{
  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer   = LEDC_TIMER_0;
  cfg.pin_d0 = Y2_GPIO_NUM;  cfg.pin_d1 = Y3_GPIO_NUM;
  cfg.pin_d2 = Y4_GPIO_NUM;  cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d4 = Y6_GPIO_NUM;  cfg.pin_d5 = Y7_GPIO_NUM;
  cfg.pin_d6 = Y8_GPIO_NUM;  cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_xclk  = XCLK_GPIO_NUM;
  cfg.pin_pclk  = PCLK_GPIO_NUM;
  cfg.pin_vsync = VSYNC_GPIO_NUM;
  cfg.pin_href  = HREF_GPIO_NUM;
  cfg.pin_sscb_sda = SIOD_GPIO_NUM;
  cfg.pin_sscb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn  = PWDN_GPIO_NUM;
  cfg.pin_reset = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = CAM_XCLK_HZ;
  cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size   = CAM_FRAMESIZE;
  cfg.jpeg_quality = CAM_JPEG_QUALITY;
  cfg.fb_count     = CAM_FB_COUNT;
  cfg.fb_location  = CAMERA_FB_IN_PSRAM;
  cfg.grab_mode    = CAM_GRAB_MODE;

  esp_err_t err = esp_camera_init(&cfg);
  if (err != ESP_OK)
  {
    Serial.printf("[cam ] init FAILED: 0x%04X\n", err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s != nullptr)
  {
    int vf = -1;
    int hm = -1;
    if (s->set_vflip != nullptr)   vf = s->set_vflip(s, CAM_VFLIP);
    if (s->set_hmirror != nullptr) hm = s->set_hmirror(s, CAM_HMIRROR);
    Serial.printf("[cam ] orientation vflip=%d(%d) hmirror=%d(%d)\n",
                  CAM_VFLIP, vf, CAM_HMIRROR, hm);
    Serial.printf("[cam ] init ok, PID 0x%04X, framesize %d, fb %d\n",
                  s->id.PID, s->status.framesize, CAM_FB_COUNT);
  }
  else
  {
    Serial.println("[cam ] init ok, sensor handle unavailable");
  }
  return true;
}

/* capture task: keep the newest frame in g_jpg */
static void capture_task(void *arg)
{
  for (;;)
  {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb)
    {
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }

    if (xSemaphoreTake(g_lock, portMAX_DELAY) == pdTRUE)
    {
      if (fb->len > g_jpgCap)
      {
        uint8_t *p = (uint8_t *)heap_caps_realloc(g_jpg, fb->len, MALLOC_CAP_SPIRAM);
        if (p != nullptr)
        {
          g_jpg = p;
          g_jpgCap = fb->len;
        }
      }
      if ((g_jpg != nullptr) && (fb->len <= g_jpgCap))
      {
        memcpy(g_jpg, fb->buf, fb->len);
        g_jpgLen = fb->len;
        g_frames++;
      }
      xSemaphoreGive(g_lock);
    }
    esp_camera_fb_return(fb);
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

/* Copy the newest complete JPEG while holding the mutex only for memcpy.
 * Returns 0 if there is no frame or the destination cannot hold the full JPEG.
 */
static size_t copy_latest(uint8_t *dst, size_t capacity, uint32_t *frameId = nullptr)
{
  size_t n = 0;
  if (dst == nullptr || g_lock == nullptr) return 0;

  if (xSemaphoreTake(g_lock, pdMS_TO_TICKS(100)) == pdTRUE)
  {
    if (g_jpg != nullptr && g_jpgLen > 0 && g_jpgLen <= capacity)
    {
      n = g_jpgLen;
      memcpy(dst, g_jpg, n);
      if (frameId != nullptr) *frameId = g_frames;
    }
    xSemaphoreGive(g_lock);
  }
  return n;
}

/* ---------------- Link Frame Helpers (shared with cam_node / TM4C) ---------------- */
static uint16_t crc16_ccitt(const uint8_t *p, size_t n)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++)
  {
    crc ^= (uint16_t)p[i] << 8;
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

static uint32_t read32(const uint8_t *p) {
 return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static void write32(uint8_t *p,uint32_t v) {
 p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);p[2]=(uint8_t)(v>>16);p[3]=(uint8_t)(v>>24);
}
static bool link_send(uint8_t cmd,const uint8_t *data,uint8_t len) {
 if(len>32) return false;
 uint8_t b[42]={SOF0,SOF1,PROTO_VER,NODE_ID,cmd,len,(uint8_t)g_rcSeq,(uint8_t)(g_rcSeq>>8)};
 if(len) memcpy(b+8,data,len);
 uint16_t crc=crc16_ccitt(b+2,6+len);b[8+len]=(uint8_t)crc;b[9+len]=(uint8_t)(crc>>8);
 g_rcSeq++;return Serial1.write(b,10+len)==(size_t)(10+len);
}
static void send_control(uint8_t op,uint32_t epoch) {
 // A lease expiry or second phone must not replace an unconfirmed ESTOP
 // transaction. ESTOP already includes DISARM; keep retrying its latch.
 portENTER_CRITICAL(&g_rcMux);
 bool estopPriority=g_controlWaiting && g_waitOp==OP_ESTOP && op!=OP_ESTOP && op!=OP_STATUS;
 portEXIT_CRITICAL(&g_rcMux);
 if(estopPriority)return;
 uint8_t d[9]={op};write32(d+1,g_session);write32(d+5,epoch);
 uint16_t seq=g_rcSeq;
 bool ok=link_send(CMD_RC_CONTROL,d,9);
 portENTER_CRITICAL(&g_rcMux);
 if(!ok) g_rcTxErrors++;
 if(op!=OP_STATUS) { g_controlWaiting=true;g_waitOp=op;g_waitSeq=seq;g_waitMs=millis(); }
 portEXIT_CRITICAL(&g_rcMux);
}
static void link_receive(void) {
 static uint8_t b[42];static size_t n=0;static uint32_t last=0;
 unsigned budget=256;
 while(budget-- && Serial1.available()) {
  uint8_t c=(uint8_t)Serial1.read();uint32_t now=millis();
  if(n && (uint32_t)(now-last)>50) n=0;
  last=now;
  if(n==0) { if(c==SOF0)b[n++]=c;continue; }
  if(n==1 && c!=SOF1) { n=(c==SOF0)?1:0;continue; }
  b[n++]=c;
  if(n==6 && b[5]>32) { n=0;continue; }
  if(n<10 || n!=(size_t)(10+b[5])) continue;
  n=0;uint8_t len=b[5];
  if(b[2]!=PROTO_VER||b[3]!=NODE_ID||crc16_ccitt(b+2,len+6)!=(uint16_t)(b[8+len]|((uint16_t)b[9+len]<<8))) {
   portENTER_CRITICAL(&g_rcMux);g_rxErrors++;portEXIT_CRITICAL(&g_rcMux);continue;
  }
  if(b[4]==0x01 && len==0) { link_send(0x81,nullptr,0); }
  else if(b[4]==0x07 && len==0) {
   uint8_t d[4]={(uint8_t)(g_camOk?1:0),(uint8_t)(g_mjpegOk?1:0),1,0};link_send(0x82,d,4);
  } else if(b[4]==REPLY_RC_STATUS && len==26 && b[8]==1 && read32(b+14)==g_session) {
   uint32_t ep=read32(b+18);
   portENTER_CRITICAL(&g_rcMux);
   bool gap=!g_haveRemote || (uint32_t)(now-g_remoteMs)>700;
   if(gap || ep!=g_remoteEpoch || !(b[9]&1)) { g_rcLin=g_rcTurn=0; }
   g_remoteEpoch=ep;g_remoteMs=now;g_haveRemote=true;
   g_remoteFlags=b[9];g_remoteOp=b[10];g_remoteResult=b[11];g_ackSeq=(uint16_t)(b[12]|((uint16_t)b[13]<<8));g_faults=read32(b+22);
   if(!remote_motion_locked(now)) { g_rcLin=g_rcTurn=0; }
   if(g_controlWaiting && g_ackSeq==g_waitSeq && g_remoteOp==g_waitOp &&
      (g_waitOp!=OP_ESTOP || ((g_remoteFlags & REMOTE_ESTOP) && (g_faults & TM4C_FAULT_ESTOP)))) g_controlWaiting=false;
   portEXIT_CRITICAL(&g_rcMux);
  }
 }
}

static const char kIndexHtml[] PROGMEM = R"HTML(
<!doctype html><html lang="zh-CN"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>R6 CAM</title>
<style>
  :root{color-scheme:dark}
  body{margin:0;padding:14px;background:#0f1115;color:#e7e9ee;
       font-family:system-ui,-apple-system,"Segoe UI",sans-serif}
  h1{font-size:17px;margin:0 0 4px;font-weight:600}
  h1 span{color:#6aa8ff;font-weight:400;font-size:13px}
  .sub{font-size:12px;color:#7b8494;margin-bottom:10px}
  #wrap{position:relative;max-width:760px}
  img{width:100%;display:block;border-radius:10px;background:#000}
  .bar{display:flex;gap:10px;align-items:center;margin-top:10px;
       font-size:13px;color:#9aa3b2;flex-wrap:wrap}
  a{color:#6aa8ff;text-decoration:none;padding:6px 10px;
    border:1px solid #26304a;border-radius:8px}
  a:active{background:#1a2233}
  .dot{width:8px;height:8px;border-radius:50%;background:#3ddc84;
       display:inline-block;margin-right:6px}
  .fps{color:#7b8494}
  .pad{margin-top:14px;max-width:420px}
  .pad .row{display:flex;gap:10px;justify-content:center;margin-bottom:10px}
  .pad button{flex:1;min-height:56px;font-size:16px;font-weight:600;color:#e7e9ee;
              background:#1a2233;border-radius:12px;
              border:1px solid #2c3548;-webkit-user-select:none;user-select:none;
              touch-action:none}
  .pad button.on{background:#2b6cb0;border-color:#4c8fe0}
  .pad button.stop{background:#7a1f1f;border-color:#a33;max-width:120px}
  .pad .spd{display:flex;align-items:center;gap:10px;font-size:13px;color:#9aa3b2;
            justify-content:center}
  .pad input[type=range]{flex:1;max-width:220px}
  #modeinfo{text-align:center;font-size:12px;color:#65c9a3;margin-top:8px}
  #tx{text-align:center;font-size:12px;color:#6aa8ff;margin-top:6px}
</style></head><body>
<h1>R6 CAM <span>640x480 · 热点 R6CAM</span></h1>
<div class="sub">手机连接 R6CAM 后可查看实时画面并控制小车；MJPEG 使用独立视频端口。</div>
<div id="wrap"><img id="v" alt="live"></div>
<div class="bar">
  <span><span class="dot"></span>在线</span>
  <a id="mode" href="#" onclick="toggle();return false;">切到 MJPEG 视频流</a>
  <a id="snap" href="/jpg" target="_blank" rel="noopener">单张快照</a>
  <a href="/status">运行状态</a>
</div>

<div class="pad">
  <div class="row"><button id="connect">连接控制</button><button id="arm" disabled>使能 ARM</button><button id="disarm">解除使能</button></div>
  <div class="row"><button id="estop" class="stop">紧急停车</button><button id="reset" disabled>复位急停</button></div>
  <div id="state">正在读取 TM4C 状态…</div>
  <div id="modeinfo">驱动模式：双轮独立 PI 闭环 RPM（QEI 编码器反馈）</div>
  <div class="row"><button data-k="f">▲ 前进</button></div>
  <div class="row">
    <button data-k="l">◀ 左转</button>
    <button id="stop">■ 普通停车</button>
    <button data-k="r">右转 ▶</button>
  </div>
  <div class="row"><button data-k="b">▼ 后退</button></div>
  <div class="spd">直行速度目标 <input id="spd" type="range" min="30" max="100" value="60">
    <span id="spdv">60%</span></div>
  <div class="spd">转向速度目标 <input id="tspd" type="range" min="30" max="100" value="60">
    <span id="tspdv">60%</span></div>
  <div id="tx">指令：停</div>
</div>
<script>
  // Single outstanding image request; no duplicate prefetch and no stale mode callback.
  var useMjpeg=false,timer=null,videoGeneration=0;
  var v=document.getElementById('v'),btn=document.getElementById('mode');
  var snapshotUrl='http://'+location.hostname+':82/jpg';
  document.getElementById('snap').href=snapshotUrl;
  function burst(){
    if(useMjpeg)return;
    var gen=videoGeneration;
    v.onload=function(){if(!useMjpeg&&gen===videoGeneration)timer=setTimeout(burst,120);};
    v.onerror=function(){if(!useMjpeg&&gen===videoGeneration)timer=setTimeout(burst,500);};
    v.src=snapshotUrl+'?t='+Date.now();
  }
  function toggle(){
    clearTimeout(timer);videoGeneration++;v.onload=v.onerror=null;useMjpeg=!useMjpeg;
    v.removeAttribute('src');
    if(useMjpeg){v.src='http://'+location.hostname+':81/stream';btn.textContent='切回连拍模式';}
    else{btn.textContent='切到 MJPEG 视频流';burst();}
  }
  burst();

  var st={f:0,b:0,l:0,r:0},key='',seq=0,busy=false,ready=false;
  var spd=document.getElementById('spd'),spdv=document.getElementById('spdv'),tspd=document.getElementById('tspd'),tspdv=document.getElementById('tspdv'),tx=document.getElementById('tx');
  var state=document.getElementById('state');
  function clearPad(){st={f:0,b:0,l:0,r:0};document.querySelectorAll('[data-k]').forEach(b=>b.classList.remove('on'));}
  async function post(path,extra='',emergency=false){
    if(!key&&!emergency)throw Error('请先连接控制');
    let n=++seq;
    let r=await fetch(path,{method:'POST',cache:'no-store',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'key='+key+'&n='+n+extra});
    let text=await r.text();if(!r.ok)throw Error(text);return text;
  }
  async function connect(){
    clearPad();ready=false;
    try{let r=await fetch('/api/session',{method:'POST',cache:'no-store'});let t=await r.text();if(!r.ok)throw Error(t);key=JSON.parse(t).key;seq=0;tx.textContent='控制已连接，请点击使能';}
    catch(e){tx.textContent=e.message;}
  }
  async function sendNow(){
    if(busy||!key||document.hidden)return;
    busy=true;let lin=(st.f-st.b)*Math.round(58*Number(spd.value)/100),turn=(st.r-st.l)*Number(tspd.value);
    if(!ready)lin=turn=0;
    try{await post('/cmd','&lin='+lin+'&turn='+turn);}
    catch(e){clearPad();ready=false;tx.textContent=e.message;}
    finally{busy=false;}
  }
  document.querySelectorAll('[data-k]').forEach(btn=>{
    let k=btn.dataset.k;
    btn.onpointerdown=e=>{e.preventDefault();if(!ready)return;btn.setPointerCapture(e.pointerId);st[k]=1;btn.classList.add('on');sendNow();};
    function up(e){e.preventDefault();st[k]=0;btn.classList.remove('on');sendNow();}
    btn.onpointerup=up;btn.onpointercancel=up;btn.onlostpointercapture=up;
  });
  async function action(path){clearPad();ready=false;try{tx.textContent=await post(path,'',path==='/estop');}catch(e){tx.textContent=e.message;}}
  document.getElementById('connect').onclick=connect;
  document.getElementById('arm').onclick=()=>action('/arm');
  document.getElementById('disarm').onclick=()=>action('/disarm');
  document.getElementById('estop').onclick=()=>action('/estop');
  document.getElementById('reset').onclick=()=>{if(confirm('确认急停原因已排除且车轮附近安全？复位后需重新 ARM。'))action('/reset_estop');};
  document.getElementById('stop').onpointerdown=e=>{e.preventDefault();clearPad();post('/stop').catch(e=>tx.textContent=e.message);};
  function updateSpeedLabel(){spdv.textContent=spd.value+'% / '+Math.round(58*Number(spd.value)/100)+' RPM';tspdv.textContent=tspd.value+'% / '+Math.round(58*Number(tspd.value)/100)+' RPM';}
  updateSpeedLabel();
  spd.oninput=()=>{updateSpeedLabel();sendNow();};
  tspd.oninput=()=>{updateSpeedLabel();sendNow();};
  setInterval(sendNow,100);
  function release(){clearPad();if(key)post('/stop').catch(()=>{});}
  window.addEventListener('blur',release);
  document.addEventListener('visibilitychange',()=>{release();});
  window.addEventListener('pagehide',()=>{clearPad();if(key)navigator.sendBeacon('/disarm',new URLSearchParams({key:key,n:++seq}));});
  async function status(){
    try{let r=await fetch('/api/status',{cache:'no-store'});let s=await r.json();
      ready=!!key&&s.uart_online&&s.closed_loop_capable&&s.closed_loop_active&&s.armed&&s.motion_allowed&&!s.pending&&!s.estop&&s.faults===0;
      if(!ready)clearPad();
      document.getElementById('arm').disabled=!key||!s.uart_online||!s.closed_loop_capable||!s.motion_allowed||!s.neutral_ready||s.estop||s.faults!==0||s.pending||s.armed;
      document.getElementById('reset').disabled=!key||!s.uart_online||!s.estop||s.armed||s.faults!==2048||s.pending;
      state.textContent=!s.uart_online?'UART 离线，禁止运动':
        !s.closed_loop_capable?'TM4C 未加载闭环遥控固件，禁止运动':
        s.estop?'急停已锁存；排障后复位，再使能':
        s.armed?(s.closed_loop_active&&s.motion_allowed&&s.faults===0?'已使能：双轮 PI 闭环；按住方向键行驶':'已使能但闭环/安全条件未就绪，禁止运动'):
        (s.neutral_ready?'未使能；点击 ARM（闭环 RPM）':'等待零速心跳');
      state.textContent+=' | 故障 0x'+s.faults.toString(16)+' | '+s.fps+' fps';
      if(s.result)state.textContent+=' | 命令被拒绝：'+({1:'仍有故障，需排障',2:'等待零速心跳后再使能',3:'状态已变化，请重试',4:'未知命令'}[s.result]||s.result);
    }catch(e){ready=false;clearPad();state.textContent='网络中断，禁止运动';}
    setTimeout(status,250);
  }
  connect();status();
</script>
</body></html>
)HTML";

static bool parse_int_arg(const String &value, int32_t &out)
{
  if (value.length() == 0) return false;
  const char *begin = value.c_str();
  char *end = nullptr;
  long parsed = strtol(begin, &end, 10);
  if (end == begin || *end != '\0' || parsed < INT32_MIN || parsed > INT32_MAX)
    return false;
  out = (int32_t)parsed;
  return true;
}

// One active page owns control. Random token + monotonic request sequence
// reject delayed HTTP movement after Stop. This is not Internet authentication.
static bool parse_u32(const String &s,uint32_t &out,unsigned base) {
 if(!s.length() || s.length()>(base==16?8u:10u))return false;
 uint64_t value=0;
 for(unsigned i=0;i<s.length();i++) {
  char c=s[i];unsigned digit=(c>='0'&&c<='9')?c-'0':(c>='a'&&c<='f')?c-'a'+10:(c>='A'&&c<='F')?c-'A'+10:255;
  if(digit>=base)return false;value=value*base+digit;if(value>UINT32_MAX)return false;
 }
 out=(uint32_t)value;return true;
}
static bool authorize(void) {
 uint32_t key=0,seq=0;
 if(!parse_u32(server.arg("key"),key,16)||!parse_u32(server.arg("n"),seq,10)) { server.send(400,"text/plain","invalid control token/sequence");return false; }
 bool ok;
 portENTER_CRITICAL(&g_rcMux);
 uint32_t delta=seq-g_webSeq;
 ok=g_owner && key==g_owner && (uint32_t)(millis()-g_ownerLast)<1000 && delta && delta<0x80000000u;
 if(ok) { g_webSeq=seq;g_ownerLast=millis(); }
 portEXIT_CRITICAL(&g_rcMux);
 if(!ok) server.send(409,"text/plain","control lease expired, busy, or stale request; reconnect control");
 return ok;
}
static void handle_session(void) {
 uint32_t now=millis();uint32_t token=esp_random();if(!token)token=1;
 portENTER_CRITICAL(&g_rcMux);
 bool busy=g_owner && (uint32_t)(now-g_ownerLast)<1000;
 if(!busy) { g_owner=token;g_ownerLast=now;g_rcLastCmd=now;g_webSeq=0;g_rcLin=g_rcTurn=0;if(g_pending!=OP_ESTOP)g_pending=OP_DISARM;g_requestGeneration++; }
 portEXIT_CRITICAL(&g_rcMux);
 if(busy) { server.send(409,"text/plain","another page owns control; close it and wait 1 second");return; }
 char b[64];snprintf(b,sizeof(b),"{\"key\":\"%08x\"}",(unsigned)token);server.send(200,"application/json",b);
}
static void handle_cmd(void) {
 if(!authorize())return;
 int32_t lin=0,turn=0;
 if(!server.hasArg("lin")||!server.hasArg("turn")||!parse_int_arg(server.arg("lin"),lin)||!parse_int_arg(server.arg("turn"),turn)||lin < -RC_LIN_MAX||lin>RC_LIN_MAX||turn < -100||turn>100) {
  server.send(400,"text/plain","invalid lin/turn");return;
 }
 portENTER_CRITICAL(&g_rcMux);
 bool ok=remote_motion_locked(millis()) && !g_pending && !g_controlWaiting;
 if(ok || (!lin&&!turn)) { g_rcLin=ok?(int16_t)lin:0;g_rcTurn=ok?(int16_t)turn:0;g_rcLastCmd=millis(); }
 else { g_rcLin=g_rcTurn=0;g_requestGeneration++; }
 portEXIT_CRITICAL(&g_rcMux);
 server.send(ok||(!lin&&!turn)?200:409,"text/plain",ok?"accepted":"disarmed, pending, or UART stale");
}
static void handle_stop(void) {
 if(!authorize())return;
 portENTER_CRITICAL(&g_rcMux);g_rcLin=g_rcTurn=0;g_rcLastCmd=millis();g_requestGeneration++;portEXIT_CRITICAL(&g_rcMux);
 server.send(200,"text/plain","normal stop accepted; Armed preserved");
}
static void handle_control(uint8_t op) {
 // Emergency stop is intentionally available to every connected phone.
 if(op!=OP_ESTOP && !authorize())return;
 portENTER_CRITICAL(&g_rcMux);
 uint32_t now=millis();
 bool ok=(op==OP_ESTOP||op==OP_DISARM)||
         (!g_pending && !g_controlWaiting &&
          ((op==OP_ARM && remote_arm_locked(now)) || (op==OP_RESET_ESTOP && remote_reset_locked(now))));
 if(ok) {
  g_rcLin=g_rcTurn=0;g_rcLastCmd=now;g_requestGeneration++;
  if(g_pending!=OP_ESTOP)g_pending=op;
 }
 portEXIT_CRITICAL(&g_rcMux);
 server.send(ok?202:409,"text/plain",ok?"queued; wait for TM4C status":"not ready: UART, neutral heartbeat, safety fault, or command pending");
}

static void handle_root(void)
{
  server.send_P(200, "text/html", kIndexHtml);
  Serial.printf("[http] / from %s\n", server.client().remoteIP().toString().c_str());
}

static void handle_jpg(void)
{
  String url=String("http://")+WiFi.softAPIP().toString()+":"+String(SNAPSHOT_PORT)+"/jpg";
  server.sendHeader("Location",url,true);
  server.send(302,"text/plain","Snapshot moved to port 82");
}

static void handle_status(void) {
 uint32_t age,ep,faults,sent,errors,rx;uint8_t flags,op,result;uint16_t ack;bool have,waiting;
 portENTER_CRITICAL(&g_rcMux);
 age=millis()-g_remoteMs;ep=g_remoteEpoch;faults=g_faults;flags=g_remoteFlags;op=g_remoteOp;result=g_remoteResult;ack=g_ackSeq;
 sent=g_rcSent;errors=g_rcTxErrors;rx=g_rxErrors;have=g_haveRemote;waiting=g_controlWaiting||g_pending;
 portEXIT_CRITICAL(&g_rcMux);
 char b[700];snprintf(b,sizeof(b),
  "{\"uart_online\":%s,\"armed\":%s,\"estop\":%s,\"motion_allowed\":%s,\"neutral_ready\":%s,\"closed_loop_capable\":%s,\"closed_loop_active\":%s,\"faults\":%u,\"status_age_ms\":%u,\"epoch\":%u,\"last_op\":%u,\"result\":%u,\"ack_seq\":%u,\"pending\":%s,\"frames\":%u,\"fps\":%u,\"clients\":%u,\"heap\":%u,\"psram_free\":%u,\"rc_sent\":%u,\"rc_tx_errors\":%u,\"rx_errors\":%u,\"cam_ok\":%s,\"mjpeg_ok\":%s,\"link_task_ok\":%s}",
  have&&age<700?"true":"false",flags&1?"true":"false",flags&2?"true":"false",flags&4?"true":"false",flags&16?"true":"false",
  flags&REMOTE_CL_CAPABLE?"true":"false",flags&REMOTE_CL_ACTIVE?"true":"false",
  (unsigned)faults,(unsigned)age,(unsigned)ep,op,result,ack,waiting?"true":"false",(unsigned)g_frames,(unsigned)g_fps,(unsigned)WiFi.softAPgetStationNum(),
  (unsigned)ESP.getFreeHeap(),(unsigned)ESP.getFreePsram(),(unsigned)sent,(unsigned)errors,(unsigned)rx,g_camOk?"true":"false",g_mjpegOk?"true":"false",g_linkTaskOk?"true":"false");
server.sendHeader("Cache-Control","no-store");server.send(200,"application/json",b);
}
static void handle_status_page(void) {
  server.send(200,"text/html",R"PAGE(<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>R6 运行状态</title><style>body{font:16px system-ui;background:#0f1115;color:#eee;padding:20px}td{padding:7px;border-bottom:1px solid #333}a{color:#6aa8ff}</style><a href="/">返回控制</a><h1>R6 运行状态</h1><p id="msg"></p><table id="data"></table><script>async function show(){try{let s=await(await fetch('/api/status',{cache:'no-store'})).json();document.getElementById('msg').textContent=!s.uart_online?'UART 状态过期，禁止运动':!s.closed_loop_capable?'TM4C 未启用闭环遥控固件':s.estop?'急停锁存':s.armed?(s.closed_loop_active?'已使能：双轮 PI 闭环':'已使能但闭环未激活'):'未使能';let labels={uart_online:'主控串口在线',armed:'已使能',estop:'急停锁存',motion_allowed:'安全条件允许运动',neutral_ready:'零速心跳就绪',closed_loop_capable:'支持手机闭环遥控',closed_loop_active:'手机 PI 闭环已启用',faults:'故障位图',status_age_ms:'状态年龄 ms',epoch:'安全代次',last_op:'最近操作',result:'操作结果',ack_seq:'应答序号',pending:'等待主控确认',frames:'摄像头帧数',fps:'帧率',clients:'Wi-Fi 客户端',heap:'空闲内存',psram_free:'空闲 PSRAM',rc_sent:'遥控发送帧数',rc_tx_errors:'发送错误',rx_errors:'接收错误',cam_ok:'摄像头正常',mjpeg_ok:'视频流可用',link_task_ok:'串口任务正常'};document.getElementById('data').innerHTML=Object.entries(s).map(([k,v])=>'<tr><td>'+(labels[k]||k)+'</td><td>'+v+'</td></tr>').join('')}catch(e){document.getElementById('msg').textContent='连接中断'}setTimeout(show,500)}show()</script>)PAGE");
}

/* Flash LED controls retained from the original cam_rc.ino. */
static void handle_led(void)
{
  bool on = server.hasArg("on") && (server.arg("on") == "1");
  int level = server.hasArg("level") ? server.arg("level").toInt() : 0;

  if (!on)
  {
    pinMode(FLASH_LED_PIN, INPUT);
    server.send(200, "text/plain", "led off (pin=INPUT)");
    Serial.println("[led ] off (pin=INPUT)");
    return;
  }

  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, level ? HIGH : LOW);
  char msg[48];
  snprintf(msg, sizeof(msg), "led on (pin=%s)", level ? "HIGH" : "LOW");
  server.send(200, "text/plain", msg);
  Serial.printf("[led ] on, GPIO%d driven %s\n", FLASH_LED_PIN, level ? "HIGH" : "LOW");
}

/* Backward-compatible redirect: MJPEG itself is served independently on :81. */
static void handle_stream_redirect(void)
{
  String url = String("http://") + WiFi.softAPIP().toString() + ":" + String(MJPEG_PORT) + "/stream";
  server.sendHeader("Location", url, true);
  server.send(302, "text/plain", "MJPEG moved to port 81");
}

static bool read_http_line(WiFiClient &client, char *out, size_t capacity, uint32_t timeoutMs)
{
  if (capacity < 2) return false;
  size_t used = 0;
  uint32_t started = millis();

  while (client.connected() && (uint32_t)(millis() - started) < timeoutMs)
  {
    while (client.available())
    {
      int c = client.read();
      if (c < 0) break;
      if (c == '\r') continue;
      if (c == '\n')
      {
        out[used] = '\0';
        return true;
      }
      if (used + 1 < capacity) out[used++] = (char)c;
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  out[used] = '\0';
  return false;
}

static bool stream_write_all(WiFiClient &client, const uint8_t *data, size_t length)
{
  size_t offset = 0;
  uint32_t lastProgress = millis();
  while (offset < length && client.connected())
  {
    size_t written = client.write(data + offset, length - offset);
    if (written > 0)
    {
      offset += written;
      lastProgress = millis();
    }
    else
    {
      if ((uint32_t)(millis() - lastProgress) > STREAM_WRITE_TIMEOUT_MS) return false;
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  }
  return offset == length;
}

/* Snapshot traffic never occupies the control WebServer. */
static void snapshot_server_task(void *arg)
{
  (void)arg;
  snapshotServer.begin();
  for(;;)
  {
    WiFiClient client=snapshotServer.available();
    if(!client){vTaskDelay(pdMS_TO_TICKS(10));continue;}
    char line[192];
    bool request=read_http_line(client,line,sizeof(line),500) &&
                 (strncmp(line,"GET /jpg ",9)==0 || strncmp(line,"GET /jpg?",9)==0);
    bool done=false;
    uint32_t start=millis();
    for(unsigned i=0;request && i<32 && (uint32_t)(millis()-start)<1000;i++)
    {
      if(!read_http_line(client,line,sizeof(line),300))break;
      if(!line[0]){done=true;break;}
    }
    size_t n=(request&&done&&g_camOk)?copy_latest(g_scratch,g_scratchCap):0;
    if(n)
    {
      char header[192];
      int len=snprintf(header,sizeof(header),"HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",(unsigned)n);
      if(len>0 && (size_t)len<sizeof(header) && stream_write_all(client,(const uint8_t*)header,(size_t)len))
        (void)stream_write_all(client,g_scratch,n);
    }
    else
    {
      const char *error="HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
      (void)stream_write_all(client,(const uint8_t*)error,strlen(error));
    }
    client.stop();
  }
}

static void serve_mjpeg_client(WiFiClient &client)
{
  char requestLine[160];
  if (!read_http_line(client, requestLine, sizeof(requestLine), STREAM_LINE_TIMEOUT_MS))
  {
    client.stop();
    return;
  }

  bool isStreamRequest = (strncmp(requestLine, "GET /stream ", 12) == 0);
  char headerLine[192];
  bool headersDone = false;
  for (int i = 0; i < 32; ++i)
  {
    if (!read_http_line(client, headerLine, sizeof(headerLine), STREAM_LINE_TIMEOUT_MS)) break;
    if (headerLine[0] == '\0') { headersDone = true; break; }
  }

  if (!isStreamRequest || !headersDone || !g_mjpegOk)
  {
    client.println(!g_mjpegOk ? "HTTP/1.1 503 Service Unavailable" : "HTTP/1.1 404 Not Found");
    client.println("Connection: close");
    client.println("Content-Length: 0");
    client.println();
    client.stop();
    return;
  }

  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: multipart/x-mixed-replace; boundary=r6frame");
  client.println("Cache-Control: no-store");
  client.println("Access-Control-Allow-Origin: *");
  client.println("Connection: close");
  client.println();
  client.setNoDelay(true);

  portENTER_CRITICAL(&g_rcMux);
  g_streams++;
  portEXIT_CRITICAL(&g_rcMux);
  Serial.printf("[http] MJPEG start from %s\n", client.remoteIP().toString().c_str());

  uint32_t lastFrameId = 0;
  while (client.connected())
  {
    uint32_t frameId = 0;
    size_t n = copy_latest(g_streamScratch, g_streamScratchCap, &frameId);
    if (n == 0 || frameId == lastFrameId)
    {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    lastFrameId = frameId;

    char partHeader[96];
    int headerLen = snprintf(partHeader, sizeof(partHeader),
                             "--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                             kBoundary, (unsigned)n);
    if (headerLen <= 0 || (size_t)headerLen >= sizeof(partHeader)) break;
    if (!stream_write_all(client, (const uint8_t *)partHeader, (size_t)headerLen)) break;
    if (!stream_write_all(client, g_streamScratch, n)) break;
    if (!stream_write_all(client, (const uint8_t *)"\r\n", 2)) break;
    vTaskDelay(pdMS_TO_TICKS(MJPEG_FRAME_MS));
  }

  Serial.println("[http] MJPEG end");
  client.stop();
}

static void stream_server_task(void *arg)
{
  (void)arg;
  streamServer.begin();
  Serial.printf("[http] MJPEG server on port %u (%s)\n",
                (unsigned)MJPEG_PORT, g_mjpegOk ? "ready" : "disabled: no buffer");

  for (;;)
  {
    WiFiClient client = streamServer.available();
    if (!client)
    {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    serve_mjpeg_client(client);
  }
}

/* Single UART owner, 5 ms RX service and 50 ms RC heartbeat. No UART writes
 * from HTTP or video tasks. ARM/RESET are never automatically retried. */
static void rc_tx_task(void *arg) {
 (void)arg;uint32_t lastTx=0,lastPoll=0;bool expired=false,wasOnline=false;
 for(;;) {
  link_receive();uint32_t now=millis();uint32_t ep,gen;int16_t lin,turn;uint8_t op;bool online,phone;
  portENTER_CRITICAL(&g_rcMux);
  online=remote_online_locked(now);
  phone=g_owner && (uint32_t)(now-g_rcLastCmd)<=RC_INPUT_MS && (uint32_t)(now-g_ownerLast)<1000;
  if((!phone&&!expired)||(!online&&wasOnline)) {
   g_rcLin=g_rcTurn=0;g_requestGeneration++;
   if(g_pending!=OP_ESTOP)g_pending=OP_DISARM;
  }
  expired=!phone;wasOnline=online;
  if(g_controlWaiting && g_waitOp==OP_ESTOP && (uint32_t)(now-g_waitMs)>100)g_pending=OP_ESTOP;
  if(g_controlWaiting && g_waitOp!=OP_ESTOP && (uint32_t)(now-g_waitMs)>800) { g_controlWaiting=false;g_rcLin=g_rcTurn=0;if(g_pending!=OP_ESTOP)g_pending=OP_DISARM; }
  op=g_pending;g_pending=0;ep=g_remoteEpoch;lin=g_rcLin;turn=g_rcTurn;gen=g_requestGeneration;
  if(!remote_motion_locked(now) || !phone || op || g_controlWaiting)lin=turn=0;
  if(!remote_motion_locked(now))g_rcLin=g_rcTurn=0;
  portEXIT_CRITICAL(&g_rcMux);
  portENTER_CRITICAL(&g_rcMux);
  if((op==OP_ARM||op==OP_RESET_ESTOP) &&
     (gen!=g_requestGeneration || g_pending==OP_ESTOP || g_controlWaiting ||
      (op==OP_ARM && !remote_arm_locked(millis())) ||
      (op==OP_RESET_ESTOP && !remote_reset_locked(millis()))))op=0;
  portEXIT_CRITICAL(&g_rcMux);
  if(op && ((op!=OP_ARM&&op!=OP_RESET_ESTOP)||(online&&phone)))send_control(op,ep);
  if((uint32_t)(now-lastPoll)>=200) { lastPoll=now;send_control(OP_STATUS,0); }
  if((uint32_t)(now-lastTx)>=RC_SEND_MS) {
   lastTx=now;
   // A newer Stop/ESTOP arriving during this iteration must invalidate snapshot.
   portENTER_CRITICAL(&g_rcMux);
   if(gen!=g_requestGeneration || !remote_motion_locked(millis()) || g_pending || g_controlWaiting)lin=turn=0;
   portEXIT_CRITICAL(&g_rcMux);
   uint8_t d[13]={(uint8_t)lin,(uint8_t)((uint16_t)lin>>8),(uint8_t)turn,(uint8_t)((uint16_t)turn>>8),0};
   write32(d+5,g_session);write32(d+9,ep);bool ok=link_send(CMD_RC_STATE,d,13);
   portENTER_CRITICAL(&g_rcMux);if(ok)g_rcSent++;else g_rcTxErrors++;portEXIT_CRITICAL(&g_rcMux);
  }
  vTaskDelay(pdMS_TO_TICKS(5));
 }
}

static void fps_task(void *arg)
{
  uint32_t last = 0;
  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(1000));
    uint32_t now = g_frames;
    g_fps = now - last;
    last = now;
  }
}

void setup()
{
  g_session=esp_random();if(!g_session)g_session=1;
  Serial.begin(115200);
  Serial1.begin(LINK_BAUD, SERIAL_8N1, 13, 14);   /* GPIO13 RX, GPIO14 TX */
  delay(300);
  Serial.println();
  Serial.println("[boot] R6 ESP32-CAM cam_rc_v3_fixed phone ARM/RESET");
  Serial.printf("[link] UART1 115200 8N1, TX=GPIO14 RX=GPIO13, RC=%u Hz, lease=%u ms\n",
                1000U / RC_SEND_MS, (unsigned)RC_INPUT_MS);

  pinMode(FLASH_LED_PIN, INPUT);
  esp_log_level_set("*", ESP_LOG_ERROR);

  g_lock = xSemaphoreCreateMutex();
  if (g_lock == nullptr)
  {
    Serial.println("[mem ] ERROR: frame mutex allocation failed");
  }

  g_scratchCap = JPEG_BUFFER_CAP;
  g_scratch = (uint8_t *)heap_caps_malloc(g_scratchCap, MALLOC_CAP_SPIRAM);
  if (g_scratch == nullptr)
  {
    Serial.println("[mem ] JPEG snapshot buffer PSRAM alloc failed; trying 64 KB internal");
    g_scratchCap = 64U * 1024U;
    g_scratch = (uint8_t *)malloc(g_scratchCap);
  }

  g_streamScratchCap = JPEG_BUFFER_CAP;
  g_streamScratch = (uint8_t *)heap_caps_malloc(g_streamScratchCap, MALLOC_CAP_SPIRAM);
  g_mjpegOk = (g_streamScratch != nullptr);
  if (!g_mjpegOk)
  {
    g_streamScratchCap = 0;
    Serial.println("[mem ] MJPEG disabled: dedicated PSRAM buffer allocation failed");
  }

  Serial.printf("[mem ] heap=%u psram_free=%u jpg_buf=%u stream_buf=%u\n",
                (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram(),
                (unsigned)g_scratchCap, (unsigned)g_streamScratchCap);

  g_camOk = (g_lock != nullptr) && camera_init();
  if (!g_camOk)
  {
    g_mjpegOk = false;
    Serial.println("[cam ] disabled - check camera ribbon / power; RC and Wi-Fi remain available");
  }

  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  bool apOk = WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("[wifi] softAP(%s) %s, IP %s\n", AP_SSID, apOk ? "OK" : "FAILED",
                WiFi.softAPIP().toString().c_str());

  server.on("/",       handle_root);
  server.on("/jpg",    handle_jpg);
  server.on("/status", handle_status_page);
  server.on("/api/status", HTTP_GET, handle_status);
  server.on("/api/session", HTTP_POST, handle_session);
  server.on("/arm", HTTP_POST, [](){handle_control(OP_ARM);});
  server.on("/disarm", HTTP_POST, [](){handle_control(OP_DISARM);});
  server.on("/estop", HTTP_POST, [](){handle_control(OP_ESTOP);});
  server.on("/reset_estop", HTTP_POST, [](){handle_control(OP_RESET_ESTOP);});
  server.on("/led",    handle_led);
  server.on("/stream", handle_stream_redirect);  /* legacy URL -> port 81 */
  server.on("/cmd", HTTP_POST, handle_cmd);
  server.on("/stop", HTTP_POST, handle_stop);
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();
  Serial.println("[http] control server on port 80");

  if (g_camOk)
  {
    BaseType_t captureResult = xTaskCreatePinnedToCore(capture_task, "capture", 8192, NULL, 5, NULL, 0);
    if (captureResult != pdPASS)
    {
      g_camOk = false;
      g_mjpegOk = false;
      Serial.println("[task] ERROR: capture task creation failed; camera and MJPEG disabled");
    }
    else
    {
      xTaskCreatePinnedToCore(fps_task, "fps", 2048, NULL, 1, NULL, 0);
    }
  }

  if (g_mjpegOk)
  {
    if (xTaskCreatePinnedToCore(stream_server_task, "mjpeg", 8192, NULL, 2, NULL, 1) != pdPASS)
    {
      g_mjpegOk = false;
      Serial.println("[task] ERROR: MJPEG server task creation failed");
    }
  }

  if(g_camOk && g_scratch && xTaskCreatePinnedToCore(snapshot_server_task,"snapshot",6144,NULL,2,NULL,1)!=pdPASS)
    Serial.println("[task] ERROR: snapshot server unavailable");

  g_linkTaskOk=(xTaskCreatePinnedToCore(rc_tx_task, "rc_uart", 4096, NULL, 5, NULL, 1)==pdPASS);
  if (!g_linkTaskOk)
  {
    Serial.println("[task] FATAL: UART RC task creation failed; no RC frames will be sent");
  }

  Serial.println("--------------------------------------------------");
  Serial.printf("  SSID       : %s\n", AP_SSID);
  Serial.printf("  password   : %s\n", AP_PASS);
  Serial.printf("  control URL: http://%s/\n", WiFi.softAPIP().toString().c_str());
  Serial.printf("  MJPEG URL  : http://%s:%u/stream\n", WiFi.softAPIP().toString().c_str(), (unsigned)MJPEG_PORT);
  Serial.printf("  orientation: vflip=%d hmirror=%d\n", CAM_VFLIP, CAM_HMIRROR);
  Serial.println("--------------------------------------------------");
}

void loop()
{
  server.handleClient();

  static uint32_t lastStatMs = 0;
  uint32_t nowMs = millis();
  if ((uint32_t)(nowMs - lastStatMs) >= 2000)
  {
    lastStatMs = nowMs;
    uint32_t sent;
    uint32_t errors;
    int16_t lin;
    int16_t turn;
    portENTER_CRITICAL(&g_rcMux);
    sent = g_rcSent;
    errors = g_rcTxErrors;
    lin = g_rcLin;
    turn = g_rcTurn;
    portEXIT_CRITICAL(&g_rcMux);

    Serial.printf("[stat] frames=%u fps=%u streams=%u clients=%d heap=%u psram=%u rc_sent=%u rc_tx_err=%u lin=%d turn=%d\n",
                  (unsigned)g_frames, (unsigned)g_fps, (unsigned)g_streams,
                  WiFi.softAPgetStationNum(), (unsigned)ESP.getFreeHeap(),
                  (unsigned)ESP.getFreePsram(), (unsigned)sent, (unsigned)errors,
                  (int)lin, (int)turn);
  }
  delay(1);
}
