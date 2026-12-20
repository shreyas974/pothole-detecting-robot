/*
 * ============================================================================
 *  POTHOLE DETECTING ROBOT  -  ESP32-CAM (AI-Thinker) firmware
 * ============================================================================
 *  - Wi-Fi hotspot "PotholeBot" (password pothole123) -> open http://192.168.4.1
 *  - Live video, robot status, manual driving pad, hazard log with photos + GPS
 *  - Every hazard reported by the Arduino is photographed and saved to microSD:
 *        /pothole_00001.jpg ...  and  /potholes.csv  (Excel / Google Maps ready)
 *
 *  LINK TO ARDUINO (UART0, 38400 baud)
 *    ESP32-CAM U0R (GPIO3) <- Arduino D10 through 1k/2k divider (5V -> 3.3V)
 *    ESP32-CAM U0T (GPIO1) -> Arduino D9
 *  Disconnect these two wires while flashing the ESP32-CAM.
 *
 *  ARDUINO IDE SETTINGS
 *    Board: "AI Thinker ESP32-CAM"   (esp32 by Espressif, core 2.0.x or 3.x)
 *    Partition scheme: "Huge APP (3MB No OTA/1MB SPIFFS)"   PSRAM: Enabled
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "FS.h"
#include "SD_MMC.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ============================ USER SETTINGS =================================
const char *AP_SSID  = "PotholeBot";
const char *AP_PASS  = "pothole123";   // at least 8 characters
const char *STA_SSID = "";             // optional: your phone hotspot / router
const char *STA_PASS = "";             //           (leave "" for hotspot-only)

#define LINK_BAUD          38400        // must match the Arduino sketch
#define FLASH_LED_PIN      4
#define FLASH_DEFAULT      0            // 0 = off, 1 = flash for hazard photos, 2 = always on
#define MAX_EVENTS         40           // hazards kept in memory for the dashboard
#define DISABLE_BROWNOUT   0            // set 1 only if a weak supply keeps resetting the board
#define LOG_PATH           "/potholes.csv"
#define LAST_JPG_MAX       (200 * 1024)

// ===================== AI-Thinker ESP32-CAM camera pins =====================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ================================ DATA ======================================
struct HazardEvent {
  uint32_t n;            // photo / log number (survives reboots via the CSV)
  uint16_t ardId;        // Arduino's own counter
  char     type[10];
  float    depth, jolt;
  double   lat, lng;
  uint8_t  sats;
  char     utc[22];
  uint32_t ms;
  bool     saved;        // photo stored on SD
};

struct RobotStatus {
  char   mode[8]  = "-";
  char   state[12] = "-";
  float  dist = 0, base = 0, jolt = 0;
  double lat = 0, lng = 0;
  int    sats = 0, speed = 0, count = 0, imu = 0;
  uint32_t at = 0;       // millis() of last status line
};

HazardEvent evs[MAX_EVENTS];
int  evHead = 0, evCount = 0;
RobotStatus st;
SemaphoreHandle_t dataMtx, sdMtx;

bool camOk = false, sdOk = false;
uint32_t nextId = 1;
uint8_t *lastJpg = nullptr;
size_t   lastJpgLen = 0;
uint32_t lastJpgN = 0;
volatile int  flashMode = FLASH_DEFAULT;
volatile bool snapRequested = false;

httpd_handle_t webHttpd = NULL, streamHttpd = NULL;

// ============================== HELPERS =====================================
void lockData()   { xSemaphoreTake(dataMtx, portMAX_DELAY); }
void unlockData() { xSemaphoreGive(dataMtx); }
void lockSd()     { xSemaphoreTake(sdMtx, portMAX_DELAY); }
void unlockSd()   { xSemaphoreGive(sdMtx); }

// Keep only safe characters (text from the link ends up in JSON / HTML)
void copyClean(char *dst, const char *src, size_t n, const char *extra = "") {
  size_t i = 0;
  for (; *src && i < n - 1; src++) {
    char c = *src;
    if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || strchr(extra, c)) dst[i++] = c;
  }
  dst[i] = 0;
}

int splitCsv(char *s, char *out[], int maxFields) {
  int n = 0;
  out[n++] = s;
  for (; *s && n < maxFields; s++)
    if (*s == ',') { *s = 0; out[n++] = s + 1; }
  return n;
}

void photoPath(uint32_t n, char *buf, size_t len) { snprintf(buf, len, "/pothole_%05lu.jpg", (unsigned long)n); }

void sendCmd(char c) { Serial.write('#'); Serial.write(c); }

// ============================== CAMERA ======================================
bool initCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer   = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM;  c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM;  c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  if (psramFound()) {
    c.frame_size = FRAMESIZE_VGA;  c.jpeg_quality = 12; c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM; c.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    c.frame_size = FRAMESIZE_QVGA; c.jpeg_quality = 15; c.fb_count = 1;
    c.fb_location = CAMERA_FB_IN_DRAM;  c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }
  if (esp_camera_init(&c) != ESP_OK) return false;
  sensor_t *s = esp_camera_sensor_get();
  if (s) { s->set_vflip(s, 0); s->set_hmirror(s, 0); }   // set to 1 if the image is upside down
  return true;
}

void applyFlashIdle() { digitalWrite(FLASH_LED_PIN, flashMode == 2 ? HIGH : LOW); }

// Takes a photo, keeps a copy in RAM and saves it to SD. Returns true if a photo exists.
bool takePhoto(uint32_t n, bool &saved) {
  saved = false;
  if (!camOk) return false;
  if (flashMode >= 1) { digitalWrite(FLASH_LED_PIN, HIGH); delay(150); }
  camera_fb_t *fb = esp_camera_fb_get();          // drop a possibly stale frame
  if (fb) esp_camera_fb_return(fb);
  fb = esp_camera_fb_get();
  applyFlashIdle();
  if (!fb) return false;

  lockData();
  if (lastJpg && fb->len <= LAST_JPG_MAX) { memcpy(lastJpg, fb->buf, fb->len); lastJpgLen = fb->len; lastJpgN = n; }
  unlockData();

  if (sdOk) {
    char path[32]; photoPath(n, path, sizeof(path));
    lockSd();
    File f = SD_MMC.open(path, FILE_WRITE);
    if (f) { saved = f.write(fb->buf, fb->len) == fb->len; f.close(); }
    unlockSd();
  }
  esp_camera_fb_return(fb);
  return true;
}

// ================================ SD CARD ===================================
uint32_t countLogLines() {
  File f = SD_MMC.open(LOG_PATH, FILE_READ);
  if (!f) return 0;
  uint32_t lines = 0; uint8_t buf[512]; size_t r;
  while ((r = f.read(buf, sizeof(buf))) > 0)
    for (size_t i = 0; i < r; i++) if (buf[i] == '\n') lines++;
  f.close();
  return lines;
}

void initSd() {
  // 1-bit mode leaves GPIO4 (flash LED), 12 and 13 free
  sdOk = SD_MMC.begin("/sdcard", true) && SD_MMC.cardType() != CARD_NONE;
  if (sdOk) {
    uint32_t lines = countLogLines();      // header + one line per hazard
    nextId = lines >= 1 ? lines : 1;
  }
}

void appendLog(const HazardEvent &e) {
  if (!sdOk) return;
  lockSd();
  bool isNew = !SD_MMC.exists(LOG_PATH);
  File f = SD_MMC.open(LOG_PATH, FILE_APPEND);
  if (f) {
    if (isNew) f.println("n,utc,uptime_s,arduino_id,type,depth_cm,jolt_g,lat,lng,sats,photo,google_maps");
    char path[32]; photoPath(e.n, path, sizeof(path));
    f.printf("%lu,%s,%lu,%u,%s,%.1f,%.2f,%.6f,%.6f,%u,%s,",
             (unsigned long)e.n, e.utc, (unsigned long)(e.ms / 1000), e.ardId, e.type,
             e.depth, e.jolt, e.lat, e.lng, e.sats, e.saved ? path + 1 : "none");
    if (e.lat != 0 || e.lng != 0) f.printf("\"https://maps.google.com/?q=%.6f,%.6f\"\n", e.lat, e.lng);
    else f.print("no-fix\n");
    f.close();
  }
  unlockSd();
}

// ============================ EVENT HANDLING ================================
void recordEvent(HazardEvent &e) {
  e.n  = nextId++;
  e.ms = millis();
  takePhoto(e.n, e.saved);
  appendLog(e);
  lockData();
  evs[evHead] = e;
  evHead = (evHead + 1) % MAX_EVENTS;
  if (evCount < MAX_EVENTS) evCount++;
  unlockData();
}

void parseEvent(char *s) {   // id,type,depth,jolt,lat,lng,sats,utc
  char *f[9];
  if (splitCsv(s, f, 9) < 8) return;
  HazardEvent e = {};
  e.ardId = (uint16_t)atoi(f[0]);
  copyClean(e.type, f[1], sizeof(e.type));
  e.depth = atof(f[2]); e.jolt = atof(f[3]);
  e.lat   = atof(f[4]); e.lng  = atof(f[5]);
  e.sats  = (uint8_t)atoi(f[6]);
  copyClean(e.utc, f[7], sizeof(e.utc), ":-");
  if (!e.utc[0]) strcpy(e.utc, "-");
  recordEvent(e);
}

void parseStatus(char *s) {  // mode,state,dist,base,lat,lng,sats,speed,events,jolt,imu
  char *f[12];
  if (splitCsv(s, f, 12) < 11) return;
  lockData();
  copyClean(st.mode, f[0], sizeof(st.mode));
  copyClean(st.state, f[1], sizeof(st.state));
  st.dist = atof(f[2]); st.base = atof(f[3]);
  st.lat  = atof(f[4]); st.lng  = atof(f[5]);
  st.sats = atoi(f[6]); st.speed = atoi(f[7]); st.count = atoi(f[8]);
  st.jolt = atof(f[9]); st.imu = atoi(f[10]);
  st.at   = millis();
  unlockData();
}

void manualSnapshot() {
  HazardEvent e = {};
  lockData();
  e.lat = st.lat; e.lng = st.lng; e.sats = st.sats;
  unlockData();
  strcpy(e.type, "MANUAL");
  strcpy(e.utc, "-");
  recordEvent(e);
}

char rxLine[160];
size_t rxLen = 0;
void readLink() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      rxLine[rxLen] = 0;
      char *p;
      if ((p = strstr(rxLine, "$PH,")) != NULL) parseEvent(p + 4);
      else if ((p = strstr(rxLine, "$ST,")) != NULL) parseStatus(p + 4);
      rxLen = 0;
    } else if (rxLen < sizeof(rxLine) - 1) {
      rxLine[rxLen++] = c;
    } else {
      rxLen = 0;   // overflow / garbage
    }
  }
}

// ============================ WEB DASHBOARD =================================
static const char INDEX_HTML[] PROGMEM = R"rawliteral(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Pothole Robot</title>
<style>
:root{--bg:#0f1419;--card:#182029;--line:#2a343f;--txt:#e6edf3;--mute:#8b98a5;--acc:#f5a524;--bad:#f0524f;--ok:#3fb950}
*{box-sizing:border-box}body{margin:0;font:14px/1.45 system-ui,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--txt)}
header{display:flex;justify-content:space-between;align-items:center;padding:12px 16px;border-bottom:1px solid var(--line)}
h1{font-size:18px;margin:0}h2{font-size:15px;margin:0 0 10px}
.dot{display:inline-block;width:9px;height:9px;border-radius:50%;background:var(--bad);margin-right:6px}.dot.on{background:var(--ok)}
main{display:grid;gap:14px;padding:14px;grid-template-columns:minmax(0,1.35fr) minmax(0,1fr);max-width:1200px;margin:auto}
@media(max-width:820px){main{grid-template-columns:1fr}}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px}.full{grid-column:1/-1}
.cam{width:100%;aspect-ratio:4/3;background:#000;border-radius:8px;object-fit:contain;display:block}
.stats{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.stat{background:#1f2933;border-radius:8px;padding:8px}.stat b{display:block;font-size:17px;font-variant-numeric:tabular-nums}.stat span{color:var(--mute);font-size:12px}
.pad{display:grid;grid-template-columns:repeat(3,68px);gap:6px;justify-content:center;margin:14px 0}
button,select{background:#25303b;color:var(--txt);border:1px solid var(--line);border-radius:8px;padding:10px 12px;font-size:14px;cursor:pointer}
.pad button{font-size:20px;touch-action:none;user-select:none;-webkit-user-select:none}
button:active,.pad button.held{background:var(--acc);color:#000}
.row{display:flex;gap:6px;flex-wrap:wrap;align-items:center}.stop{background:var(--bad)}
table{width:100%;border-collapse:collapse}td,th{padding:7px 6px;border-bottom:1px solid var(--line);text-align:left;font-size:13px;vertical-align:middle}
th{color:var(--mute);font-weight:500}td img{width:84px;border-radius:4px;display:block}
.tag{padding:2px 7px;border-radius:4px;font-size:11px;font-weight:700}
.POTHOLE{background:var(--bad)}.HUMP{background:var(--acc);color:#000}.ROUGH{background:#6e7681}.TILT{background:#a371f7}.MANUAL{background:#388bfd}
a{color:var(--acc)}.mute{color:var(--mute)}.scroll{overflow-x:auto}
</style></head><body>
<header><h1>Pothole Detecting Robot</h1><div><span id="dot" class="dot"></span><span id="link">connecting...</span></div></header>
<main>
<section class="card"><img id="cam" class="cam" alt="live camera">
<div class="row" style="margin-top:10px"><button onclick="snap()">Snapshot</button>
<label class="mute">Flash <select id="flash" onchange="fetch('/flash?m='+this.value)"><option value="0">Off</option><option value="1">Photos only</option><option value="2">Always on</option></select></label>
<a href="/log.csv" style="margin-left:auto">Download CSV log</a></div></section>
<section class="card"><h2>Robot</h2>
<div class="stats">
<div class="stat"><span>Mode</span><b id="mode">-</b></div>
<div class="stat"><span>State</span><b id="state">-</b></div>
<div class="stat"><span>Speed</span><b id="speed">-</b></div>
<div class="stat"><span>Ground</span><b id="dist">-</b></div>
<div class="stat"><span>Baseline</span><b id="base">-</b></div>
<div class="stat"><span>Shock</span><b id="jolt">-</b></div>
<div class="stat" style="grid-column:span 2"><span>GPS</span><b id="gps">-</b></div>
<div class="stat"><span>Hazards</span><b id="count">0</b></div>
</div>
<div class="pad"><span></span><button data-c="F">&#9650;</button><span></span>
<button data-c="L">&#9664;</button><button class="stop" onclick="cmd('S')">&#9632;</button><button data-c="R">&#9654;</button>
<span></span><button data-c="B">&#9660;</button><span></span></div>
<div class="row"><button onclick="cmd('A')">Auto patrol</button><button onclick="cmd('S')">Pause</button><button onclick="cmd('G')">Resume</button><button onclick="cmd('M')">Manual</button></div>
<div class="row" style="margin-top:6px"><button onclick="cmd('D')">Speed -</button><button onclick="cmd('U')">Speed +</button><button onclick="cmd('C')">Recalibrate</button><button onclick="cmd('T')">Test alarm</button></div>
<p class="mute" style="margin:10px 0 0">Keyboard: arrow keys / WASD to drive, space to stop.</p>
</section>
<section class="card full"><h2>Detected hazards</h2><div class="scroll"><table>
<thead><tr><th>#</th><th>Type</th><th>Size</th><th>Shock</th><th>Location</th><th>Time</th><th>Photo</th></tr></thead>
<tbody id="rows"><tr><td colspan="7" class="mute">No hazards yet</td></tr></tbody></table></div></section>
</main>
<script>
const $=id=>document.getElementById(id);
$('cam').src=location.protocol+'//'+location.hostname+':81/stream';
function cmd(c){fetch('/cmd?c='+c).catch(()=>{});}
function snap(){fetch('/snap').then(()=>setTimeout(poll,800));}
let timer=null,heldBtn=null;
function startDrive(c,btn){cmd(c);clearInterval(timer);timer=setInterval(()=>cmd(c),200);if(btn){heldBtn=btn;btn.classList.add('held');}}
function stopDrive(){if(timer){clearInterval(timer);timer=null;cmd('S');}if(heldBtn){heldBtn.classList.remove('held');heldBtn=null;}}
document.querySelectorAll('[data-c]').forEach(b=>{
 b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);startDrive(b.dataset.c,b);});
 ['pointerup','pointercancel','lostpointercapture'].forEach(n=>b.addEventListener(n,stopDrive));
});
const keys={ArrowUp:'F',ArrowDown:'B',ArrowLeft:'L',ArrowRight:'R',w:'F',s:'B',a:'L',d:'R'};
addEventListener('keydown',e=>{if(e.key===' '){e.preventDefault();stopDrive();cmd('S');return;}const c=keys[e.key];if(!c||e.repeat)return;e.preventDefault();startDrive(c);});
addEventListener('keyup',e=>{if(keys[e.key])stopDrive();});
function hms(ms){const s=Math.floor(ms/1000);return Math.floor(s/3600)+':'+String(Math.floor(s/60)%60).padStart(2,'0')+':'+String(s%60).padStart(2,'0');}
function size(e){if(e.type==='POTHOLE')return e.depth<0?'very deep':e.depth.toFixed(1)+' cm deep';if(e.type==='HUMP')return (-e.depth).toFixed(1)+' cm high';return '-';}
function loc(e){return (e.lat||e.lng)?'<a target="_blank" href="https://maps.google.com/?q='+e.lat+','+e.lng+'">'+e.lat.toFixed(5)+', '+e.lng.toFixed(5)+'</a>':'<span class="mute">no GPS fix</span>';}
let sig='';
function render(ev){
 $('rows').innerHTML=ev.length?ev.map(e=>'<tr><td>'+e.n+'</td><td><span class="tag '+e.type+'">'+e.type+'</span></td><td>'+size(e)+'</td><td>'+e.jolt.toFixed(2)+' g</td><td>'+loc(e)+'</td><td>'+(e.utc!=='-'?e.utc.replace('T',' '):'up '+hms(e.t))+'</td><td>'+(e.img?'<a target="_blank" href="/photo?n='+e.n+'"><img loading="lazy" src="/photo?n='+e.n+'"></a>':'<span class="mute">-</span>')+'</td></tr>').join(''):'<tr><td colspan="7" class="mute">No hazards yet</td></tr>';
}
async function poll(){
 try{
  const s=await (await fetch('/status')).json();
  const live=s.linkAge>=0&&s.linkAge<4;
  $('dot').className='dot'+(live?' on':'');
  $('link').textContent=live?'Arduino linked':'no data from Arduino';
  $('mode').textContent=s.mode;$('state').textContent=s.state;$('speed').textContent=s.speed;
  $('dist').textContent=s.dist<0?'no echo':s.dist.toFixed(1)+' cm';$('base').textContent=s.base.toFixed(1)+' cm';
  $('jolt').textContent=s.imu?s.jolt.toFixed(2)+' g':'no IMU';
  $('gps').textContent=(s.lat||s.lng)?s.lat.toFixed(5)+', '+s.lng.toFixed(5)+'  ('+s.sats+' sats)':'searching... ('+s.sats+' sats)';
  $('count').textContent=s.logged;$('flash').value=s.flash;
  const ev=await (await fetch('/events')).json();
  const k=ev.length+':'+(ev[0]?ev[0].n+'/'+ev[0].img:'');
  if(k!==sig){sig=k;render(ev);}
 }catch(e){$('dot').className='dot';$('link').textContent='robot offline';}
}
poll();setInterval(poll,1000);
</script></body></html>)rawliteral";

static esp_err_t index_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t status_handler(httpd_req_t *req) {
  char buf[512];
  lockData();
  RobotStatus s = st;
  uint32_t logged = nextId - 1;
  unlockData();
  long age = s.at ? (long)((millis() - s.at) / 1000) : -1;
  snprintf(buf, sizeof(buf),
           "{\"mode\":\"%s\",\"state\":\"%s\",\"dist\":%.1f,\"base\":%.1f,\"lat\":%.6f,\"lng\":%.6f,"
           "\"sats\":%d,\"speed\":%d,\"count\":%d,\"jolt\":%.2f,\"imu\":%d,\"linkAge\":%ld,"
           "\"cam\":%s,\"sd\":%s,\"flash\":%d,\"logged\":%lu,\"uptime\":%lu}",
           s.mode, s.state, s.dist, s.base, s.lat, s.lng, s.sats, s.speed, s.count, s.jolt, s.imu, age,
           camOk ? "true" : "false", sdOk ? "true" : "false", (int)flashMode,
           (unsigned long)logged, (unsigned long)(millis() / 1000));
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t events_handler(httpd_req_t *req) {
  String out = "[";
  char item[300];
  lockData();
  for (int i = 0; i < evCount; i++) {
    const HazardEvent &e = evs[(evHead - 1 - i + MAX_EVENTS) % MAX_EVENTS];   // newest first
    bool img = e.saved || (lastJpgLen && e.n == lastJpgN);
    snprintf(item, sizeof(item),
             "%s{\"n\":%lu,\"id\":%u,\"type\":\"%s\",\"depth\":%.1f,\"jolt\":%.2f,\"lat\":%.6f,"
             "\"lng\":%.6f,\"sats\":%u,\"utc\":\"%s\",\"t\":%lu,\"img\":%s}",
             i ? "," : "", (unsigned long)e.n, e.ardId, e.type, e.depth, e.jolt, e.lat, e.lng,
             e.sats, e.utc, (unsigned long)e.ms, img ? "true" : "false");
    out += item;
  }
  unlockData();
  out += "]";
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, out.c_str(), out.length());
}

static bool queryValue(httpd_req_t *req, const char *key, char *val, size_t len) {
  char q[64];
  return httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
         httpd_query_key_value(q, key, val, len) == ESP_OK;
}

static esp_err_t cmd_handler(httpd_req_t *req) {
  char v[4] = {0};
  if (!queryValue(req, "c", v, sizeof(v)) || !v[0] || !strchr("AGSMFBLRUDCT", v[0])) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad command");
    return ESP_FAIL;
  }
  sendCmd(v[0]);
  return httpd_resp_send(req, "OK", 2);
}

static esp_err_t snap_handler(httpd_req_t *req) {
  snapRequested = true;               // the photo is taken in loop(), not in the web task
  return httpd_resp_send(req, "OK", 2);
}

static esp_err_t flash_handler(httpd_req_t *req) {
  char v[4] = {0};
  if (queryValue(req, "m", v, sizeof(v))) { flashMode = constrain(atoi(v), 0, 2); applyFlashIdle(); }
  return httpd_resp_send(req, "OK", 2);
}

// 1 = sent, 0 = not found (nothing sent), -1 = error while sending
static int sendSdFile(httpd_req_t *req, const char *path, const char *type) {
  if (!sdOk) return 0;
  lockSd();
  File f = SD_MMC.open(path, FILE_READ);
  if (!f || f.isDirectory()) { if (f) f.close(); unlockSd(); return 0; }
  uint8_t *buf = (uint8_t *)malloc(4096);
  int result = buf ? 1 : -1;
  if (buf) {
    httpd_resp_set_type(req, type);
    size_t r;
    while ((r = f.read(buf, 4096)) > 0)
      if (httpd_resp_send_chunk(req, (const char *)buf, r) != ESP_OK) { result = -1; break; }
    free(buf);
  }
  f.close();
  unlockSd();
  if (result == 1) httpd_resp_send_chunk(req, NULL, 0);
  return result;
}

static esp_err_t photo_handler(httpd_req_t *req) {
  char v[12] = {0};
  uint32_t n = queryValue(req, "n", v, sizeof(v)) ? strtoul(v, NULL, 10) : 0;
  if (n) {
    char path[32]; photoPath(n, path, sizeof(path));
    int r = sendSdFile(req, path, "image/jpeg");
    if (r == 1) return ESP_OK;
    if (r < 0)  return ESP_FAIL;
  }
  esp_err_t res = ESP_FAIL;
  lockData();
  if (lastJpgLen && (n == 0 || n == lastJpgN)) {
    httpd_resp_set_type(req, "image/jpeg");
    res = httpd_resp_send(req, (const char *)lastJpg, lastJpgLen);
  }
  unlockData();
  if (res != ESP_OK) httpd_resp_send_404(req);
  return res;
}

static esp_err_t log_handler(httpd_req_t *req) {
  httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=potholes.csv");
  if (sendSdFile(req, LOG_PATH, "text/csv") == 1) return ESP_OK;
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, sdOk ? "No hazards logged yet." : "No SD card inserted.", HTTPD_RESP_USE_STRLEN);
}

// ----- MJPEG stream on port 81 -----
#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_TYPE  = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUND = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART  = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t stream_handler(httpd_req_t *req) {
  if (!camOk) { httpd_resp_send_404(req); return ESP_FAIL; }
  char part[64];
  esp_err_t res = httpd_resp_set_type(req, STREAM_TYPE);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  while (res == ESP_OK) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) { res = ESP_FAIL; break; }
    size_t hlen = snprintf(part, sizeof(part), STREAM_PART, (unsigned)fb->len);
    res = httpd_resp_send_chunk(req, STREAM_BOUND, strlen(STREAM_BOUND));
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, part, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
  }
  return res;
}

void startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.max_uri_handlers = 12;
  cfg.stack_size = 8192;
  cfg.lru_purge_enable = true;
  httpd_uri_t uris[] = {
    {"/",        HTTP_GET, index_handler,  NULL},
    {"/status",  HTTP_GET, status_handler, NULL},
    {"/events",  HTTP_GET, events_handler, NULL},
    {"/cmd",     HTTP_GET, cmd_handler,    NULL},
    {"/snap",    HTTP_GET, snap_handler,   NULL},
    {"/flash",   HTTP_GET, flash_handler,  NULL},
    {"/photo",   HTTP_GET, photo_handler,  NULL},
    {"/log.csv", HTTP_GET, log_handler,    NULL},
  };
  if (httpd_start(&webHttpd, &cfg) == ESP_OK)
    for (auto &u : uris) httpd_register_uri_handler(webHttpd, &u);

  httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
  scfg.server_port = 81;
  scfg.ctrl_port   = cfg.ctrl_port + 1;
  httpd_uri_t streamUri = {"/stream", HTTP_GET, stream_handler, NULL};
  if (httpd_start(&streamHttpd, &scfg) == ESP_OK)
    httpd_register_uri_handler(streamHttpd, &streamUri);
}

void startWifi() {
  WiFi.mode(strlen(STA_SSID) ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  if (strlen(STA_SSID)) {
    WiFi.begin(STA_SSID, STA_PASS);
    for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(250);   // up to 10 s
  }
  WiFi.setSleep(false);                  // smoother video
}

// ============================== SETUP / LOOP ================================
void setup() {
#if DISABLE_BROWNOUT
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
#endif
  Serial.begin(LINK_BAUD);               // UART0 = link to Arduino
  Serial.setDebugOutput(false);
  dataMtx = xSemaphoreCreateMutex();
  sdMtx   = xSemaphoreCreateMutex();

  camOk = initCamera();
  initSd();
  pinMode(FLASH_LED_PIN, OUTPUT);
  applyFlashIdle();
  lastJpg = (uint8_t *)(psramFound() ? ps_malloc(LAST_JPG_MAX) : NULL);

  startWifi();
  startServers();
  // Reach the dashboard at http://192.168.4.1 on the "PotholeBot" Wi-Fi.
  // If STA_SSID is set, it is also on that network (see your router / hotspot for the IP).
}

void loop() {
  readLink();
  if (snapRequested) { snapRequested = false; manualSnapshot(); }
  delay(2);
}
