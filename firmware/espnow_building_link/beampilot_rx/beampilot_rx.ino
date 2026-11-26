// =====================================================================
//  BEAM PILOT — Autonomous Antenna Alignment & Link Recovery
//  RECEIVER / ALIGNING UNIT  (building-to-building setup)
//
//  This is the motorised unit: the Yagi is connected to THIS ESP32-WROOM-32U.
//  It measures the ESP-NOW beacon from beampilot_tx (the fixed unit on the
//  other building), finds the best direction and holds it.
//  Factory default = ESP-NOW mode. 4G-router mode can be chosen on the
//  Settings page (router details are entered there - none are stored here).
//  EE356 Group 14 — aligning unit firmware (full sketch)
//
//  Hardware (PCB pin map):
//    STEP GPIO25, DIR GPIO26, EN GPIO27 (LOW = driver on, 10k pull-up)
//    Button GPIO14 (to GND), LED GPIO13, OLED SSD1306 0x3C (SDA 21 / SCL 22)
//    Battery sense GPIO35 (100k / 22k divider)
//    Limit switches (GPIO33 HOME, GPIO32 END) are NOT used yet.
//
//  SIGNAL SOURCE (choose with SIGNAL_SOURCE below):
//    SRC_ROUTER_4G - align to a 4G TOWER. The Yagi goes to the ZTE router's
//                    antenna port; this ESP32 (with its own small omni antenna)
//                    joins the router's Wi-Fi and reads RSRP / SINR from it.
//                    Score = RSRP + 0.3 x SINR. Slower: ~8-10 s per angle.
//    SRC_ESPNOW    - original mode: the Yagi is on this ESP32 and it measures
//                    RSSI from rssi_transmitter.ino (channel 1, 50 ms interval).
//
//  Needs: ESP32 board package 3.x, "Adafruit SSD1306" + "Adafruit GFX" libraries.
//
//  v2.5 = v2.4 (Settings page, allowed range, saved position, smoothed search,
//  runner-up verify) merged with the PC-dashboard features:
//   - the web server runs in its own task on core 0, so the dashboard answers
//     while the motor moves or the router is polled; live angle during moves
//   - /data gives everything the Python dashboard reads (phase, step, run,
//     target, RSRQ, band, cell, read failures, new events, allowed range)
//   - RSRQ is measured and logged in the CSV
//   - firmware update is refused unless the antenna is at 0 deg
//   - searches start from the end of the range nearest to the antenna
//
//  START-UP RULE: power on with the antenna pointing straight at the fixed
//  unit. That position is taken as 0°. Allowed range: ANGLE_MIN..ANGLE_MAX
//  (set by the user in Settings, e.g. -90..+90 for a window installation).
//  The current position is saved in flash after every move, so the unit
//  remembers where it is after power-off (if nobody turns it by hand).
//  Button held at power-on: release before 5 s = "antenna is at 0° now"
//  (forget the saved position); hold 5 s = factory reset of all settings.
//
//  What it does:
//    1. Full alignment: coarse sweep -135..+135 (270°, 30° steps) -> fine
//       search around the best (5° ESP-NOW / 10° 4G) -> verify -> HOLD there.
//    2. Monitor: watches live RSSI every second. If it stays more than
//       DROP_DB below the peak for DEGRADE_SECONDS (e.g. someone knocks it),
//       it does a local search first, and a full sweep only if needed.
//    3. Data access with the box closed: the unit makes its own Wi-Fi
//       "BeamPilot" (password 12345678). Connect a phone/laptop and open
//       http://192.168.4.1  -> live status, last search, events, CSV download,
//       and Re-align / Go-to-0° buttons.
//
//  Wireless firmware update (OTA): on the web page tap "Firmware update"
//       (or open http://192.168.4.1/update, login admin / 12345678),
//       choose the .ino.bin from Arduino IDE "Sketch > Export Compiled Binary".
//       The antenna goes to 0° first, then the new code is written and the
//       unit restarts. EVERY new sketch must include this OTA code, otherwise
//       the next update needs USB again.
//
//  Low-battery cut-off: below 9.9 V for 10 s -> stop, go to 0°, motor driver
//       off, Wi-Fi stays on 2 min (download the CSV!), then deep sleep.
//       Below 9.3 V -> deep sleep immediately. Charge, then power off/on.
//       Check BAT_CAL against a multimeter first, or it may cut off wrongly.
//
//  Button: short press = full re-align.  Hold 2 s = go to 0° and stay idle
//          (do this before switching off, so the cable is unwound).
//  LED:    fast blink = searching, solid = aligned, slow blink = no signal,
//          short flash every 2 s = idle.
// =====================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Update.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include "mbedtls/sha256.h"
#include "mbedtls/base64.h"
#include <stdarg.h>
#include "esp_rom_sys.h"
#include "esp_sleep.h"

// ---- Early start-up markers (print even before setup() runs) ----
struct EarlyMark {
  EarlyMark(const char *m) { esp_rom_printf("%s\n", m); }
};
EarlyMark early1("[EARLY] 1 program started");

// ---------------- PINS ----------------
const int STEP_PIN = 25;
const int DIR_PIN  = 26;
const int EN_PIN   = 27;     // LOW = driver enabled
const int BTN_PIN  = 14;     // button to GND (internal pull-up used)
const int LED_PIN  = 13;
const int BAT_PIN  = 35;
const int SDA_PIN  = 21;
const int SCL_PIN  = 22;

// ---------------- MOTOR ----------------
const long STEPS_PER_REV       = 200L * 16;  // 1.8° motor, 1/16 microstep, direct drive
const int  MIN_STEP_DELAY_US   = 800;        // fastest speed (half period)
const int  START_STEP_DELAY_US = 2500;       // slow start/stop for the Yagi's inertia
const int  RAMP_US_PER_STEP    = 8;          // acceleration
const int  DEF_ANGLE_MIN       = -135;       // factory-default allowed range (Settings can change it)
const int  DEF_ANGLE_MAX       = 135;
int        ANGLE_MIN = DEF_ANGLE_MIN;        // active range, loaded from Settings
int        ANGLE_MAX = DEF_ANGLE_MAX;        // If the cable / hardware
                                             // can't do this, set it back to 90.

// ---------------- SEARCH ----------------
// (ESP-NOW values. In 4G mode setup() replaces several of them with the R4G_ values.)
const int  COARSE_STEP_DEG = 30;
unsigned long COARSE_MEASURE_MS = 3000;
int        FINE_STEP_DEG   = 5;
unsigned long FINE_MEASURE_MS   = 2000;
unsigned long VERIFY_MEASURE_MS = 4000;
const int  LOCAL_RANGE_DEG = 45;             // recovery: search ± this around last angle
const int  LOCAL_STEP_DEG  = 15;
unsigned long SETTLE_MS = 300;

// ---------------- MONITOR ----------------
float DROP_DB          = 6.0;                // realign if signal this far below peak...
int   DEGRADE_SECONDS  = 5;                  // ...for this many live updates in a row
                                             // (1 update/s ESP-NOW, 1 per 2 s in 4G mode)
const int   MON_AVG_SECONDS  = 3;            // live RSSI = average of last N seconds
const unsigned long MON_LOG_INTERVAL_MS = 10000;   // log a MONITOR row every 10 s
const unsigned long NO_SIGNAL_RETRY_MS  = 300000;  // retry full sweep every 5 min

// ---------------- SIGNAL SOURCE ----------------
// These are now SETTINGS: the user changes them on the web page
// (BeamPilot Wi-Fi -> http://192.168.4.1/settings). They are saved in the
// ESP32's flash and survive power-off and firmware updates.
// The values below are only the FACTORY DEFAULTS (used until settings are saved,
// and again after a factory reset: hold the button while switching on, 5 s).
enum SignalSource { SRC_ESPNOW, SRC_ROUTER_4G };
SignalSource SIGNAL_SOURCE = SRC_ESPNOW;      // factory default: building-to-building link

// Which 4G router the Yagi is connected to
enum RouterType { RT_ZTE, RT_HUAWEI };
RouterType ROUTER_TYPE = RT_HUAWEI;

// ZTE MF293 (SLT-Mobitel). Login = LOGIN_MULTI_USER (the method that worked).
const char *ZTE_SSID      = "";
const char *ZTE_WIFI_PASS = "";
const char *ZTE_USER      = "admin";         // router web page login
const char *ZTE_PASS      = "";

// Huawei B312-926 (Dialog). HiLink login, password_type 4 (tested OK).
// For a product sold to customers, set the factory-default router details to ""
// so the unit asks for setup on first start.
const char *HW_SSID       = "";
const char *HW_WIFI_PASS  = "";
const char *HW_USER       = "user";          // router web page login
const char *HW_PASS       = "";

// Active router details (loaded from saved settings in setup())
String ROUTER_SSID, ROUTER_WIFI_PASS, ROUTER_USER, ROUTER_PASS;

// 4G timing: the router updates its values only every ~2-4 s
const unsigned long R4G_SETTLE_MS     = 4000;   // ignore old values after a move
const unsigned long R4G_POLL_MS       = 1000;   // ask the router every 1 s
const unsigned long R4G_COARSE_MS     = 6000;   // measuring time per coarse angle
const unsigned long R4G_FINE_MS       = 10000;  // longer: more router updates to average
const unsigned long R4G_VERIFY_MS     = 8000;
const float         R4G_VERIFY_TOL_DB = 4.0;    // verify this much below the search -> try runner-up
const bool          R4G_SMOOTH        = true;   // score each angle with its neighbours
const int           R4G_FINE_STEP_DEG = 10;     // Yagi beam is ~30-40° wide
const float         R4G_DROP_DB       = 8.0;    // 4G RSRP wobbles more than ESP-NOW RSSI
const int           R4G_DEGRADE_TICKS = 15;     // 15 x 2 s = 30 s low before re-aligning

// ---------------- RADIO / WIFI ----------------
const uint8_t CHANNEL = 1;                   // must match the transmitter (ESP-NOW mode)
const int     TX_INTERVAL_MS = 50;           // must match the transmitter (20 pkt/s)
const char   *AP_SSID = "BeamPilot";
String        AP_PASS = "12345678";          // factory default device password (min 8 chars):
                                             // BeamPilot Wi-Fi AND admin login. Changeable in Settings.
const bool    AP_OPEN = false;               // true = Wi-Fi with NO password (testing only)
// Lower Wi-Fi transmit power = smaller current spikes (helps against brownout).
// 8.5 dBm is plenty for a phone a few metres away. Max is WIFI_POWER_19_5dBm.
const wifi_power_t WIFI_TX_POWER = WIFI_POWER_15dBm;   // raised from 8.5: the router link was weak (-81 dBm)
const char   *OTA_USER = "admin";            // login for the firmware update page
#define OTA_PASS (AP_PASS.c_str())          // admin password = device password

// ---------------- BATTERY ----------------
const float BAT_DIVIDER = (100.0f + 22.0f) / 22.0f;
const float BAT_CAL     = 1.00f;             // adjust after comparing with a multimeter
const float BAT_FULL_V  = 12.6f;
const float BAT_EMPTY_V = 9.6f;
const float BAT_LOW_V   = 10.5f;             // warning only (OLED / web page)

// ---------------- LOW-BATTERY CUT-OFF ----------------
// Soft cut-off: stop searching, go to 0°, switch the motor driver off, keep
// Wi-Fi on for LOWBAT_GRACE_MS so you can download the CSV, then deep sleep.
// Hard cut-off: switch everything off and deep sleep straight away.
// After a cut-off the unit stays asleep until you charge the battery and
// switch it off and on again.
// Readings are only taken while the motor is NOT moving, and must stay low
// for several readings in a row (taken every 2 s), so a short dip won't trigger it.
const float BAT_CUTOFF_V      = 9.9f;        // 3.3 V per cell
const float BAT_HARD_CUTOFF_V = 9.3f;        // 3.1 V per cell
const int   LOWBAT_CONFIRM_READS  = 5;       // 5 x 2 s = 10 s below cut-off
const int   HARDBAT_CONFIRM_READS = 3;       // 3 x 2 s = 6 s below hard cut-off
const unsigned long LOWBAT_GRACE_MS = 120000;   // 2 min to download the log

// ---------------- DISPLAY ----------------
const uint8_t OLED_ADDR = 0x3C;

// =====================================================================
//  Types (kept above all functions for the Arduino IDE)
// =====================================================================
typedef struct {
  uint32_t seq;
} Packet;

struct Result {
  int   angle;
  float avgRssi;
  int   minRssi, maxRssi;
  int   received, expected;
  float lossPct;
  float sinr;        // 4G mode only (0 in ESP-NOW mode)
  float rsrq;        // 4G mode only (NAN if the router does not report it)
};

enum Mode { MODE_STARTUP, MODE_ALIGNING, MODE_ALIGNED, MODE_NO_SIGNAL, MODE_IDLE,
            MODE_LOW_BATTERY };
enum RowType { ROW_COARSE, ROW_FINE, ROW_LOCAL, ROW_VERIFY, ROW_MONITOR };
const char *ROW_NAMES[] = { "COARSE", "FINE", "LOCAL", "VERIFY", "MONITOR" };
const char  ROW_SHORT[] = { 'C', 'F', 'L', 'V', 'M' };

struct LogRow {
  uint32_t t;        // seconds since power-on
  uint8_t  type;
  int16_t  angle;
  float    avg;
  int16_t  mn, mx;
  uint16_t rx, ex;
  float    loss;
  float    sinr;
  float    rsrq;
};

// =====================================================================
//  Globals
// =====================================================================
Adafruit_SSD1306 display(128, 64, &Wire, -1);
WebServer server(80);
bool oledOk = false;
EarlyMark early2("[EARLY] 2 display + web server objects created");

// --- ESP-NOW counters (written in the Wi-Fi task) ---
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool     measuring = false;
volatile long     mSum = 0;
volatile int      mCount = 0, mMin = 0, mMax = -127;
volatile uint32_t mFirst = 0, mLast = 0;
volatile long     lSum = 0;            // live (per-second) counters
volatile int      lCount = 0;

// --- live RSSI (last MON_AVG_SECONDS seconds) ---
long  monSum[MON_AVG_SECONDS];
int   monCnt[MON_AVG_SECONDS];
int   monIdx = 0, monFilled = 0;
float liveAvg = -127, liveLoss = 100;
bool  liveValid = false;
uint32_t liveTick = 0;                 // increments every live update
float liveSinr = 0;

// --- 4G router ---
float  rMon[MON_AVG_SECONDS], rSin[MON_AVG_SECONDS];
bool   rOk[MON_AVG_SECONDS];
bool   routerBusy = false;             // true while a measurement polls the router
String routerIp;
String zteCookie;
String lastCell;
bool   zteLoggedIn = false;
bool   zteLoginLocked = false;         // stop trying after a wrong password / near lock-out
String hwCookie, hwToken;              // Huawei session
uint32_t zteLastLogin = 0;

// --- motor / state ---
volatile long currentSteps = 0;      // read by the web task (live angle)
int   currentAngleDeg = 0;
volatile int targetAngleDeg = 0;
volatile bool moving = false;
Mode  mode = MODE_STARTUP;
float peakRef = -127;
int   alignedAngle = 0;
bool  hasAligned = false;
int   badSeconds = 0;
uint32_t noSignalSince = 0;
uint32_t lastMonLog = 0;
char  progressText[24] = "";

volatile bool alignRequested = false;
volatile bool homeRequested  = false;

// --- data for the PC dashboard (v2.5) ---
portMUX_TYPE evMux = portMUX_INITIALIZER_UNLOCKED;   // events + text shared with the web task
volatile uint32_t evTotal = 0;         // events added since power-on
volatile uint32_t runId = 0;           // +1 at every search -> dashboard starts a new map
const char *runKind = "";              // "FULL" or "RECOVERY"
volatile int  curPhase = -1;           // ROW_ type being measured, -1 = not searching
volatile int  progStep = 0, progSteps = 0;
volatile float chosenAngle = NAN;      // direction being verified / held
volatile float lastRsrp = NAN, lastSinr = NAN, lastRsrq = NAN;
volatile uint32_t lastReadAt = 0;
char  cellBuf[24] = "";                // copies of lastCell / band for the web task
char  bandBuf[12] = "";
bool  readOkRing[20];                  // last 20 router reads: ok / failed
int   readIdx = 0, readFilled = 0;
bool  otaNotHome = false;

// --- settings ---
Preferences prefs;
bool setupNeeded = false;              // 4G mode with no router configured
bool restartRequested = false;         // set after saving settings
bool positionReset = false;            // button at power-on: antenna is at 0° now

// --- wireless firmware update ---
bool otaInProgress = false;
bool otaOk = false;
bool otaAuthFail = false;

// --- battery ---
float batV = 0;
int   lowBatCount = 0;
int   hardLowCount = 0;
bool  lowBatTrigger = false;
bool  hardLowTrigger = false;
uint32_t lowBatSince = 0;

// --- data log (RAM ring buffer, lost on power-off) ---
const int LOG_SIZE = 800;
LogRow logBuf[LOG_SIZE];
int logHead = 0, logCount = 0;

// --- event list ---
const int EV_SIZE = 25;
char events[EV_SIZE][72];
int evHead = 0, evCount = 0;

// --- points of the current/last search (for the web page) ---
const int RUN_SIZE = 60;
Result  runPts[RUN_SIZE];
uint8_t runType[RUN_SIZE];
int     runCount = 0;
EarlyMark early3("[EARLY] 3 all variables ready");

// =====================================================================
//  Web page
// =====================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Beam Pilot</title>
<style>
body{font-family:sans-serif;margin:12px;background:#111;color:#eee}
.c{background:#222;border-radius:8px;padding:10px;margin-bottom:10px}
.g{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.v{font-size:21px;font-weight:bold}.l{font-size:12px;color:#aaa}
button,a.b{background:#2a6;color:#fff;border:0;border-radius:6px;padding:10px 14px;
margin:4px 4px 0 0;font-size:15px;text-decoration:none;display:inline-block}
.r{display:flex;align-items:center;font-size:12px;margin:3px 0}
.r span{width:64px;flex:none}.bar{height:12px;background:#4af;border-radius:3px;margin-right:6px}
.best{background:#fa4}#ev{font-size:12px;font-family:monospace;white-space:pre-wrap}
</style></head><body>
<h2>Beam Pilot</h2>
<div class="c"><div class="g">
<div><div class="l">Status</div><div class="v" id="st">-</div></div>
<div><div class="l">Angle</div><div class="v" id="an">-</div></div>
<div><div class="l">Signal (live)</div><div class="v" id="rs">-</div></div>
<div><div class="l">Peak / loss</div><div class="v" id="pk">-</div></div>
<div><div class="l">Battery</div><div class="v" id="bt">-</div></div>
<div><div class="l">Progress</div><div class="v" id="pr" style="font-size:16px">-</div></div>
</div></div>
<div class="c">
<button onclick="cmd('realign')">Re-align</button>
<button onclick="cmd('home')" style="background:#a62">Go to 0&deg;</button>
<a class="b" href="/csv">Download CSV</a>
<a class="b" href="/settings" style="background:#357">Settings</a>
<a class="b" href="/update" style="background:#555">Firmware update</a></div>
<div class="c"><div class="l">Last search (avg signal per angle, orange = best)</div><div id="sw"></div></div>
<div class="c"><div class="l">Events (newest first)</div><div id="ev"></div></div>
<script>
const $=id=>document.getElementById(id);
function cmd(c){fetch('/'+c);}
async function up(){
 try{
  const d=await (await fetch('/data')).json();
  $('st').textContent=d.mode;
  $('an').textContent=d.angle+'\u00b0';
  const g=d.src=='4G';
  $('rs').textContent=d.live_ok?(g?d.rssi.toFixed(1)+' dBm / SINR '+d.sinr.toFixed(0):d.rssi.toFixed(1)+' dBm'):'no signal';
  $('pk').textContent=(d.peak>-127?d.peak.toFixed(1):'-')+' / '+d.loss.toFixed(0)+'%';
  $('bt').textContent=d.bat<3?'USB':d.bat.toFixed(2)+' V';
  $('pr').textContent=d.progress||'-';
  let bi=-1,bv=-999;
  d.pts.forEach((p,i)=>{if(p.rx>0&&p.r>bv){bv=p.r;bi=i;}});
  let h='';
  d.pts.forEach((p,i)=>{
   const lo=g?-125:-90;
   const w=p.rx>0?Math.max(2,Math.min(100,(p.r-lo)/60*100)):0;
   h+=`<div class="r"><span>${p.t} ${p.a}&deg;</span><div class="bar${i==bi?' best':''}" style="width:${w*0.6}%"></div>${p.rx>0?p.r.toFixed(1):'--'}${g?' S'+p.s.toFixed(0):''} (${p.l.toFixed(0)}%)</div>`;
  });
  $('sw').innerHTML=h||'none yet';
  $('ev').textContent=d.events.join('\n');
 }catch(e){}
}
setInterval(up,1000);up();
</script></body></html>
)rawliteral";

const char UPDATE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Beam Pilot update</title>
<style>
body{font-family:sans-serif;margin:12px;background:#111;color:#eee}
.c{background:#222;border-radius:8px;padding:12px}
button{background:#2a6;color:#fff;border:0;border-radius:6px;padding:10px 14px;font-size:15px;margin-top:10px}
progress{width:100%;height:18px;margin-top:10px}
</style></head><body>
<h2>Firmware update</h2>
<div class="c">
<p>1. Arduino IDE: <b>Sketch &gt; Export Compiled Binary</b>.<br>
2. Choose the <b>.ino.bin</b> file (not the "merged" or "bootloader" one).<br>
3. The antenna returns to 0&deg; first, then the new code is written and the unit restarts.</p>
<input type="file" id="f" accept=".bin"><br>
<button onclick="go()">Upload</button>
<progress id="p" value="0" max="100"></progress>
<div id="s"></div>
</div>
<p><a href="/" style="color:#4af">Back to status</a></p>
<script>
const $=id=>document.getElementById(id);
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
async function go(){
 const f=$('f').files[0];
 if(!f){$('s').textContent='Choose a .bin file first';return;}
 $('s').textContent='Moving antenna to 0\u00b0...';
 try{await fetch('/home');}catch(e){}
 for(let i=0;i<60;i++){
  try{const d=await (await fetch('/data')).json();
      if(d.mode=='IDLE'&&d.angle==0)break;}catch(e){}
  await sleep(500);
 }
 $('s').textContent='Uploading... do not close this page';
 const fd=new FormData();
 fd.append('firmware',f,f.name);
 const x=new XMLHttpRequest();
 x.upload.onprogress=e=>{if(e.lengthComputable)$('p').value=e.loaded/e.total*100;};
 x.onload=()=>{$('s').textContent=x.responseText;};
 x.onerror=()=>{$('s').textContent='Upload failed - move closer and try again';};
 x.open('POST','/update');
 x.send(fd);
}
</script></body></html>
)rawliteral";

const char SETTINGS_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Beam Pilot settings</title>
<style>
body{font-family:sans-serif;margin:12px;background:#111;color:#eee;max-width:520px}
.c{background:#222;border-radius:8px;padding:12px;margin-bottom:10px}
label{display:block;font-size:13px;color:#aaa;margin-top:10px}
input,select{width:100%;box-sizing:border-box;padding:9px;font-size:15px;border-radius:6px;
border:1px solid #444;background:#181818;color:#eee;margin-top:3px}
button{background:#2a6;color:#fff;border:0;border-radius:6px;padding:10px 14px;font-size:15px;margin-top:12px}
.s{background:#357}.h{font-size:12px;color:#888;margin-top:4px}
</style></head><body>
<h2>Settings</h2>
<div class="c">
<label>Signal source</label>
<select id="src"><option value="1">4G router (Yagi on the router)</option>
<option value="0">ESP-NOW beacon (Yagi on this unit)</option></select>
</div>
<div class="c" id="rbox">
<label>Router type</label>
<select id="rt"><option value="1">Huawei (HiLink, e.g. B312, B311)</option>
<option value="0">ZTE (e.g. MF293)</option></select>
<label>Router Wi-Fi name</label>
<input id="ssid" autocomplete="off">
<button class="s" onclick="scan()" id="sb">Scan for networks</button>
<select id="netsel" style="display:none;margin-top:8px"></select>
<label>Router Wi-Fi password</label>
<input id="wpass" type="password" placeholder="(unchanged)">
<label>Router web page username</label>
<input id="ruser" autocomplete="off">
<label>Router web page password</label>
<input id="rpass" type="password" placeholder="(unchanged)">
<div class="h">Usually printed on the label under the router.</div>
</div>
<div class="c">
<label>Allowed rotation range (degrees from the 0&deg; direction)</label>
<div style="display:flex;gap:8px">
<input id="amin" type="number" min="-180" max="0" step="5" placeholder="min, e.g. -90">
<input id="amax" type="number" min="0" max="180" step="5" placeholder="max, e.g. 90">
</div>
<div class="h">The motor never turns outside this range. Window installation: e.g. -90 to 90.
Negative = the direction the motor turns for "-" angles (check with Go to 0&deg; / a sweep).
Current position: <b id="pos">-</b>&deg;</div>
</div>
<div class="c">
<label>Device password (BeamPilot Wi-Fi + admin login)</label>
<input id="appass" type="password" placeholder="(unchanged)">
<div class="h">At least 8 characters. Leave empty to keep the current one.</div>
</div>
<button onclick="save()">Save and restart</button>
<div id="msg" style="margin-top:10px"></div>
<p class="h">Button held while switching on: release before 5 s = "the antenna is pointing at 0&deg; now"
(use this if it was turned by hand). Hold 5 s = factory reset.</p>
<p><a href="/" style="color:#4af">Back to status</a></p>
<script>
const $=id=>document.getElementById(id);
function show(){$('rbox').style.display=$('src').value=='1'?'block':'none';}
$('src').onchange=show;
fetch('/settings/data').then(r=>r.json()).then(d=>{
 $('src').value=d.src;$('rt').value=d.rt;$('ssid').value=d.ssid;$('ruser').value=d.ruser;
 $('amin').value=d.amin;$('amax').value=d.amax;$('pos').textContent=d.pos;show();});
async function scan(){
 $('sb').textContent='Scanning...';$('sb').disabled=true;
 try{const l=await (await fetch('/scan')).json();
  l.sort((a,b)=>b.r-a.r);
  const sel=$('netsel');sel.innerHTML='';
  sel.add(new Option('Choose a network ('+l.length+' found)',''));
  l.forEach(n=>sel.add(new Option(n.s+'   ('+n.r+' dBm)',n.s)));
  sel.style.display='block';
  $('sb').textContent='Scan again';}
 catch(e){$('sb').textContent='Scan failed - try again';}
 $('sb').disabled=false;
}
$('netsel').onchange=()=>{if($('netsel').value)$('ssid').value=$('netsel').value;};
async function save(){
 const ap=$('appass').value;
 if(ap.length&&ap.length<8){$('msg').textContent='Device password must be at least 8 characters';return;}
 if($('src').value=='1'&&!$('ssid').value){$('msg').textContent='Enter the router Wi-Fi name';return;}
 const mn=parseInt($('amin').value),mx=parseInt($('amax').value);
 if(isNaN(mn)||isNaN(mx)||mn>0||mx<0||mn<-180||mx>180||mx-mn<30){
  $('msg').textContent='Range: min -180..0, max 0..180, at least 30 deg wide';return;}
 const b=new URLSearchParams({src:$('src').value,rt:$('rt').value,ssid:$('ssid').value,
  wpass:$('wpass').value,ruser:$('ruser').value,rpass:$('rpass').value,appass:ap,amin:mn,amax:mx});
 $('msg').textContent='Saving...';
 try{const r=await fetch('/settings',{method:'POST',body:b});$('msg').textContent=await r.text();}
 catch(e){$('msg').textContent='Saved? The unit may be restarting - reconnect in 20 s.';}
}
</script></body></html>
)rawliteral";

// =====================================================================
//  Small helpers
// =====================================================================
const char *modeName(Mode m) {
  switch (m) {
    case MODE_STARTUP:   return "STARTING";
    case MODE_ALIGNING:  return "SEARCHING";
    case MODE_ALIGNED:   return "ALIGNED";
    case MODE_NO_SIGNAL: return "NO SIGNAL";
    case MODE_IDLE:      return "IDLE";
    case MODE_LOW_BATTERY: return "LOW BATTERY";
  }
  return "?";
}

void addEvent(const char *fmt, ...) {
  char msg[60];
  va_list args;
  va_start(args, fmt);
  vsnprintf(msg, sizeof(msg), fmt, args);
  va_end(args);
  char line[72];
  snprintf(line, sizeof(line), "[%lus] %s", (unsigned long)(millis() / 1000), msg);
  portENTER_CRITICAL(&evMux);                // the web task reads the list on core 0
  memcpy(events[evHead], line, sizeof(line));
  evHead = (evHead + 1) % EV_SIZE;
  if (evCount < EV_SIZE) evCount++;
  evTotal++;
  portEXIT_CRITICAL(&evMux);
  Serial.println(line);
}

void addRow(uint8_t type, const Result &r) {
  LogRow &L = logBuf[logHead];
  L.t = millis() / 1000;
  L.type = type;
  L.angle = r.angle;
  L.avg = r.avgRssi;
  L.mn = r.minRssi;
  L.mx = r.maxRssi;
  L.rx = r.received;
  L.ex = r.expected;
  L.loss = r.lossPct;
  L.sinr = r.sinr;
  L.rsrq = r.rsrq;
  logHead = (logHead + 1) % LOG_SIZE;
  if (logCount < LOG_SIZE) logCount++;

  Serial.printf("%s,%lu,%d,%.1f,%d,%d,%d,%d,%.1f,%.1f,%.1f\n", ROW_NAMES[type],
                (unsigned long)L.t, r.angle, r.avgRssi, r.minRssi, r.maxRssi,
                r.received, r.expected, r.lossPct, r.sinr, r.rsrq);
}

// =====================================================================
//  ESP-NOW receive callback
// =====================================================================
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(Packet)) return;
  Packet p;
  memcpy(&p, data, sizeof(p));
  int rssi = info->rx_ctrl->rssi;

  portENTER_CRITICAL(&mux);
  lSum += rssi;
  lCount++;
  if (measuring) {
    if (mCount == 0) mFirst = p.seq;
    mLast = p.seq;
    mSum += rssi;
    mCount++;
    if (rssi < mMin) mMin = rssi;
    if (rssi > mMax) mMax = rssi;
  }
  portEXIT_CRITICAL(&mux);
}

// =====================================================================
//  4G router (ZTE goform) — reads RSRP / SINR / cell ID
// =====================================================================
String sha256HexU(const String &s) {
  uint8_t h[32];
  mbedtls_sha256((const unsigned char *)s.c_str(), s.length(), h, 0);
  char hex[65];
  for (int i = 0; i < 32; i++) sprintf(hex + 2 * i, "%02X", h[i]);
  hex[64] = 0;
  return String(hex);
}

String jsonVal(const String &json, const char *key) {
  String k = String("\"") + key + "\":\"";
  int a = json.indexOf(k);
  if (a < 0) return "";
  a += k.length();
  int b = json.indexOf('"', a);
  if (b < 0) return "";
  return json.substring(a, b);
}

float numFrom(const String &s) {
  for (int i = 0; i < (int)s.length(); i++) {
    char c = s[i];
    if (c == '-' || c == '+' || (c >= '0' && c <= '9')) return s.substring(i).toFloat();
  }
  return NAN;
}

String zteGet(const String &cmd, int &code) {
  HTTPClient http;
  http.begin("http://" + routerIp +
             "/goform/goform_get_cmd_process?isTest=false&multi_data=1&cmd=" + cmd);
  http.setTimeout(2500);
  http.addHeader("Referer", "http://" + routerIp + "/index.html");
  if (zteCookie.length()) http.addHeader("Cookie", zteCookie);
  code = http.GET();
  String body = (code > 0) ? http.getString() : "";
  http.end();
  return body;
}

// Login method 0 (LOGIN_MULTI_USER, SHA256 with LD). Never uses the router's
// last remaining attempt, and stops for good after a wrong password.
bool zteLogin() {
  if (zteLoginLocked) return false;
  zteLastLogin = millis();

  int code;
  String n = jsonVal(zteGet("psw_fail_num_str", code), "psw_fail_num_str");
  if (n.length() && n.toInt() <= 1) {
    zteLoginLocked = true;
    addEvent("Router login: 1 attempt left - stopped");
    return false;
  }

  String ld = jsonVal(zteGet("LD", code), "LD");
  String pw = sha256HexU(sha256HexU(ROUTER_PASS) + ld);

  HTTPClient http;
  http.begin("http://" + routerIp + "/goform/goform_set_cmd_process");
  http.setTimeout(4000);
  const char *keys[] = { "Set-Cookie" };
  http.collectHeaders(keys, 1);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded; charset=UTF-8");
  http.addHeader("Referer", "http://" + routerIp + "/index.html");
  code = http.POST("isTest=false&goformId=LOGIN_MULTI_USER&user=" + String(ROUTER_USER) +
                   "&password=" + pw);
  String resp = (code > 0) ? http.getString() : "";
  String c = http.header("Set-Cookie");
  http.end();

  String result = jsonVal(resp, "result");
  if (code == 200 && result == "0") {
    if (c.length()) {
      int semi = c.indexOf(';');
      zteCookie = (semi > 0) ? c.substring(0, semi) : c;
    }
    zteLoggedIn = true;
    addEvent("Router login OK");
    return true;
  }
  if (result == "3") {
    zteLoginLocked = true;
    addEvent("Router login: wrong password - check ROUTER_PASS");
  } else {
    addEvent("Router login failed (HTTP %d, result %s)", code, result.c_str());
  }
  return false;
}

// ---------- ZTE: one reading. Logs in when values are empty. ----------
bool zteRead(float &rsrp, float &sinr, float &rsrq, String &cell, String &band) {
  for (int attempt = 0; attempt < 2; attempt++) {
    int code;
    String b = zteGet("lte_rsrp,lte_snr,lte_rsrq,lte_band,cell_id,network_type", code);
    if (code != 200) return false;
    rsrp = numFrom(jsonVal(b, "lte_rsrp"));
    sinr = numFrom(jsonVal(b, "lte_snr"));
    rsrq = numFrom(jsonVal(b, "lte_rsrq"));   // NAN if this router model doesn't report it
    cell = jsonVal(b, "cell_id");
    band = jsonVal(b, "lte_band");
    if (!isnan(rsrp)) {
      if (isnan(sinr)) sinr = 0;
      return true;
    }
    // Empty values: not logged in or session expired (e.g. someone logged in
    // from a browser). Re-login at most every 15 s; a successful login does
    // not use up the router's wrong-password attempts.
    bool mayLogin = !zteLoginLocked && (!zteLoggedIn || millis() - zteLastLogin > 15000);
    if (attempt == 0 && mayLogin) {
      zteLoggedIn = false;
      if (!zteLogin()) return false;
    } else {
      return false;
    }
  }
  return false;
}

// ---------- Huawei HiLink ----------
String xmlTag(const String &xml, const char *tag) {
  String open = String("<") + tag + ">";
  String close = String("</") + tag + ">";
  int a = xml.indexOf(open);
  if (a < 0) return "";
  a += open.length();
  int b = xml.indexOf(close, a);
  if (b < 0) return "";
  return xml.substring(a, b);
}

String sha256HexL(const String &s) {
  uint8_t h[32];
  mbedtls_sha256((const unsigned char *)s.c_str(), s.length(), h, 0);
  char hex[65];
  for (int i = 0; i < 32; i++) sprintf(hex + 2 * i, "%02x", h[i]);
  hex[64] = 0;
  return String(hex);
}

String base64Str(const String &s) {
  unsigned char buf[256];
  size_t olen = 0;
  if (mbedtls_base64_encode(buf, sizeof(buf) - 1, &olen,
                            (const unsigned char *)s.c_str(), s.length()) != 0) return "";
  buf[olen] = 0;
  return String((char *)buf);
}

bool hwGetSessionToken() {
  HTTPClient http;
  http.begin("http://" + routerIp + "/api/webserver/SesTokInfo");
  http.setTimeout(2500);
  int code = http.GET();
  String body = (code > 0) ? http.getString() : "";
  http.end();
  if (code != 200) return false;
  hwCookie = xmlTag(body, "SesInfo");
  hwToken  = xmlTag(body, "TokInfo");
  return hwCookie.length() > 0;
}

// password_type 4: base64( sha256hex( user + base64(sha256hex(pass)) + token ) )
// Stops for good after a failed login, so the router never locks.
bool hwLogin() {
  if (zteLoginLocked) return false;
  zteLastLogin = millis();
  if (!hwGetSessionToken()) return false;

  String pw = base64Str(sha256HexL(String(ROUTER_USER) + base64Str(sha256HexL(ROUTER_PASS)) + hwToken));
  String body = "<?xml version=\"1.0\" encoding=\"UTF-8\"?><request><Username>";
  body += ROUTER_USER;
  body += "</Username><Password>" + pw + "</Password><password_type>4</password_type></request>";

  HTTPClient http;
  http.begin("http://" + routerIp + "/api/user/login");
  http.setTimeout(4000);
  const char *keys[] = { "Set-Cookie", "__RequestVerificationTokenone", "__RequestVerificationToken" };
  http.collectHeaders(keys, 3);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded; charset=UTF-8");
  http.addHeader("Cookie", hwCookie);
  http.addHeader("__RequestVerificationToken", hwToken);
  int code = http.POST(body);
  String resp = (code > 0) ? http.getString() : "";

  if (code == 200 && resp.indexOf("<response>OK</response>") >= 0) {
    String c = http.header("Set-Cookie");
    if (c.length()) { int semi = c.indexOf(';'); hwCookie = (semi > 0) ? c.substring(0, semi) : c; }
    String t = http.header("__RequestVerificationTokenone");
    if (!t.length()) t = http.header("__RequestVerificationToken");
    if (t.length()) hwToken = t;
    http.end();
    zteLoggedIn = true;
    addEvent("Router login OK");
    return true;
  }
  http.end();
  String err = xmlTag(resp, "code");
  if (code == 200 && err.length()) {
    zteLoginLocked = true;   // wrong user/password or locked: don't try again
    addEvent("Router login failed (code %s) - check HW_USER / HW_PASS", err.c_str());
  } else {
    addEvent("Router login failed (HTTP %d)", code);
  }
  return false;
}

// Returns "" on success, otherwise a short reason
String hwFetch(float &rsrp, float &sinr, float &rsrq, String &cell, String &band) {
  HTTPClient http;
  http.begin("http://" + routerIp + "/api/device/signal");
  http.setTimeout(2500);
  if (hwCookie.length()) http.addHeader("Cookie", hwCookie);
  if (hwToken.length())  http.addHeader("__RequestVerificationToken", hwToken);
  int code = http.GET();
  String body = (code > 0) ? http.getString() : "";
  http.end();
  if (code != 200) return "http";
  if (body.indexOf("<error>") >= 0) return "auth";
  rsrp = numFrom(xmlTag(body, "rsrp"));
  sinr = numFrom(xmlTag(body, "sinr"));
  rsrq = numFrom(xmlTag(body, "rsrq"));      // NAN if missing
  cell = xmlTag(body, "cell_id");
  band = xmlTag(body, "band");               // empty on some firmware
  if (isnan(rsrp)) return "empty";
  if (isnan(sinr)) sinr = 0;
  return "";
}

bool hwRead(float &rsrp, float &sinr, float &rsrq, String &cell, String &band) {
  if (!hwCookie.length()) hwGetSessionToken();
  String err = hwFetch(rsrp, sinr, rsrq, cell, band);
  if (err == "") return true;
  if (err != "auth") return false;

  // Session expired / login needed (e.g. someone logged in from a browser).
  // Re-login at most every 15 s; a correct login doesn't count as a wrong attempt.
  bool mayLogin = !zteLoginLocked && (!zteLoggedIn || millis() - zteLastLogin > 15000);
  if (!mayLogin) return false;
  zteLoggedIn = false;
  if (!hwLogin()) return false;
  return hwFetch(rsrp, sinr, rsrq, cell, band) == "";
}

// ---------- One reading from whichever router is selected ----------
// Also returns RSRQ, remembers the last good reading for the dashboard and
// keeps a ring of the last 20 reads to show the read-failure rate.
bool routerRead(float &rsrp, float &sinr, float &rsrq, String &cell) {
  bool ok = false;
  String band;
  rsrq = NAN;
  if (WiFi.status() == WL_CONNECTED) {
    if (!routerIp.length()) routerIp = WiFi.gatewayIP().toString();
    ok = (ROUTER_TYPE == RT_HUAWEI) ? hwRead(rsrp, sinr, rsrq, cell, band)
                                    : zteRead(rsrp, sinr, rsrq, cell, band);
  }
  readOkRing[readIdx] = ok;
  readIdx = (readIdx + 1) % 20;
  if (readFilled < 20) readFilled++;
  if (ok) {
    lastRsrp = rsrp; lastSinr = sinr; lastRsrq = rsrq;
    lastReadAt = millis();
    if (band.length()) {
      portENTER_CRITICAL(&evMux);
      strlcpy(bandBuf, band.c_str(), sizeof(bandBuf));
      portEXIT_CRITICAL(&evMux);
    }
  }
  return ok;
}

// Logs an event when the router switches to a different cell / tower sector
void noteCell(const String &c) {
  if (!c.length() || c == lastCell) return;
  if (lastCell.length()) addEvent("Cell changed %s -> %s", lastCell.c_str(), c.c_str());
  else                   addEvent("Serving cell %s", c.c_str());
  lastCell = c;
  portENTER_CRITICAL(&evMux);
  strlcpy(cellBuf, c.c_str(), sizeof(cellBuf));
  portEXIT_CRITICAL(&evMux);
}

// =====================================================================
//  Live signal (called once per second)
// =====================================================================
// 4G mode: polls the router every 2 s (not during a measurement) and keeps
// the average of the last MON_AVG_SECONDS readings.
void updateLiveRouter() {
  static bool skip = false;
  skip = !skip;
  if (skip || routerBusy) return;

  float rsrp = 0, sinr = 0, rsrq = NAN;
  String cell;
  bool ok = routerRead(rsrp, sinr, rsrq, cell);
  if (ok) noteCell(cell);

  rMon[monIdx] = ok ? rsrp : 0;
  rSin[monIdx] = ok ? sinr : 0;
  rOk[monIdx]  = ok;
  monIdx = (monIdx + 1) % MON_AVG_SECONDS;
  if (monFilled < MON_AVG_SECONDS) monFilled++;

  float sR = 0, sS = 0;
  int n = 0;
  for (int i = 0; i < monFilled; i++) {
    if (rOk[i]) { sR += rMon[i]; sS += rSin[i]; n++; }
  }
  liveValid = (n > 0);
  liveAvg   = liveValid ? sR / n : -127;
  liveSinr  = liveValid ? sS / n : 0;
  liveLoss  = 100.0f * (monFilled - n) / monFilled;
  liveTick++;
}

void resetLive() {
  portENTER_CRITICAL(&mux);
  lSum = 0; lCount = 0;
  portEXIT_CRITICAL(&mux);
  monIdx = 0; monFilled = 0;
  liveValid = false; liveAvg = -127; liveLoss = 100;
}

void updateLive() {
  if (SIGNAL_SOURCE == SRC_ROUTER_4G) { updateLiveRouter(); return; }

  portENTER_CRITICAL(&mux);
  long s = lSum; int c = lCount;
  lSum = 0; lCount = 0;
  portEXIT_CRITICAL(&mux);

  monSum[monIdx] = s;
  monCnt[monIdx] = c;
  monIdx = (monIdx + 1) % MON_AVG_SECONDS;
  if (monFilled < MON_AVG_SECONDS) monFilled++;

  long totS = 0; int totC = 0;
  for (int i = 0; i < monFilled; i++) { totS += monSum[i]; totC += monCnt[i]; }

  float expected = monFilled * (1000.0f / TX_INTERVAL_MS);
  liveValid = (totC > 0);
  liveAvg   = liveValid ? (float)totS / totC : -127;
  liveLoss  = constrain(100.0f * (1.0f - totC / expected), 0.0f, 100.0f);
  liveTick++;
}

// =====================================================================
//  Battery, button, LED, OLED
// =====================================================================
void readBattery() {
  uint32_t mv = 0;
  for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(BAT_PIN);
  batV = (mv / 16.0f) / 1000.0f * BAT_DIVIDER * BAT_CAL;

  // Below 3 V means no battery (running on USB) -> no cut-off
  if (batV < 3.0f) { lowBatCount = 0; hardLowCount = 0; return; }

  lowBatCount  = (batV < BAT_CUTOFF_V)      ? lowBatCount + 1  : 0;
  hardLowCount = (batV < BAT_HARD_CUTOFF_V) ? hardLowCount + 1 : 0;

  if (lowBatCount >= LOWBAT_CONFIRM_READS && !lowBatTrigger) {
    lowBatTrigger = true;
    addEvent("Battery %.2f V below cut-off %.1f V", batV, BAT_CUTOFF_V);
  }
  if (hardLowCount >= HARDBAT_CONFIRM_READS && !hardLowTrigger) {
    hardLowTrigger = true;
    addEvent("Battery %.2f V below HARD cut-off %.1f V", batV, BAT_HARD_CUTOFF_V);
  }
}

void updateButton() {
  static bool lastRaw = false, stable = false;
  static uint32_t changeAt = 0, pressAt = 0;
  static bool longDone = false;

  bool raw = (digitalRead(BTN_PIN) == LOW);
  uint32_t now = millis();
  if (raw != lastRaw) { lastRaw = raw; changeAt = now; }
  if (now - changeAt < 30) return;               // debounce

  if (raw != stable) {
    stable = raw;
    if (stable) { pressAt = now; longDone = false; }
    else if (!longDone) {                          // released: short press
      alignRequested = true;
      addEvent("Button: re-align requested");
    }
  }
  if (stable && !longDone && now - pressAt >= 2000) {
    longDone = true;
    homeRequested = true;
    addEvent("Button: go to 0 requested");
  }
}

void updateLed() {
  uint32_t t = millis();
  bool on = false;
  switch (mode) {
    case MODE_ALIGNED:   on = true; break;
    case MODE_STARTUP:
    case MODE_ALIGNING:  on = (t / 150) % 2; break;
    case MODE_NO_SIGNAL: on = (t / 1000) % 2; break;
    case MODE_IDLE:      on = (t % 2000) < 80; break;
    case MODE_LOW_BATTERY: {                       // double blink
      uint32_t p = t % 1000;
      on = (p < 100) || (p >= 200 && p < 300);
      break;
    }
  }
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}

void drawOled() {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  display.print("BeamPilot");
  display.setCursor(80, 0);
  if (batV < 3) display.print("  USB");
  else display.printf("%5.1fV", batV);
  display.drawLine(0, 9, 127, 9, SSD1306_WHITE);

  display.setCursor(0, 13);
  if (moving) {
    display.print("Moving to ");
    display.print(targetAngleDeg);
  } else {
    display.print("Angle: ");
    display.print(currentAngleDeg);
  }
  display.write(248);   // degree symbol

  display.setCursor(0, 23);
  bool is4G = (SIGNAL_SOURCE == SRC_ROUTER_4G);
  if (liveValid) {
    if (is4G) display.printf("RSRP:%6.1f S:%4.1f", liveAvg, liveSinr);
    else      display.printf("RSSI:%5.1f  L:%3.0f%%", liveAvg, liveLoss);
  } else {
    display.print(is4G ? "RSRP: --  no reading" : "RSSI: --  no packets");
  }

  int lo = is4G ? -125 : -90;                       // bar range: lo .. lo+60 dB
  int barW = liveValid ? map(constrain((int)liveAvg, lo, lo + 60), lo, lo + 60, 0, 126) : 0;
  display.drawRect(0, 33, 128, 8, SSD1306_WHITE);
  display.fillRect(1, 34, barW, 6, SSD1306_WHITE);

  display.setCursor(0, 44);
  if (otaInProgress) {
    display.print("UPDATING FIRMWARE");
  } else {
    display.print(modeName(mode));
    if (mode == MODE_ALIGNED) display.printf(" pk%.0f", peakRef);
  }

  display.setCursor(0, 55);
  if (mode == MODE_LOW_BATTERY) display.print(progressText);
  else if (batV >= 3 && batV < BAT_LOW_V && (millis() / 500) % 2) display.print("!! LOW BATTERY !!");
  else if (mode == MODE_ALIGNING) display.print(progressText);
  else if (setupNeeded) display.print("Setup 192.168.4.1");
  else if (SIGNAL_SOURCE == SRC_ROUTER_4G && WiFi.status() != WL_CONNECTED)
    display.print("Router not connected");
  else display.printf("WiFi: %s", AP_SSID);

  display.display();
}

// =====================================================================
//  Web handlers
// =====================================================================
// Pages are sent with "no-cache" so the browser never shows an old version
// after a firmware update.
void noCache() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
}

void handleRoot() { noCache(); server.send_P(200, "text/html", INDEX_HTML); }

String jnum(float v, int dec) { return isnan(v) ? String("null") : String(v, dec); }

void handleData() {
  // copy the shared text first (short lock, no String work inside)
  char evCopy[EV_SIZE][72];
  char cell[24], band[12];
  int evN, evH;
  uint32_t evT;
  portENTER_CRITICAL(&evMux);
  memcpy(evCopy, events, sizeof(events));
  evN = evCount; evH = evHead; evT = evTotal;
  memcpy(cell, cellBuf, sizeof(cell));
  memcpy(band, bandBuf, sizeof(band));
  portEXIT_CRITICAL(&evMux);

  int okReads = 0;
  for (int i = 0; i < readFilled; i++) if (readOkRing[i]) okReads++;
  float failPct = readFilled ? 100.0f * (readFilled - okReads) / readFilled : 0;
  float age = lastReadAt ? (millis() - lastReadAt) / 1000.0f : -1;
  int n = runCount;
  int ph = curPhase;
  float liveAngle = currentSteps * 360.0f / STEPS_PER_REV;
  const char *modeTxt = otaInProgress ? "UPDATING" : (setupNeeded ? "SETUP NEEDED" : modeName(mode));

  String j;
  j.reserve(6000);
  j += "{\"fw\":\"2.5\",\"mode\":\""; j += modeTxt;
  j += "\",\"angle\":";  j += String(liveAngle, 1);
  j += ",\"moving\":";    j += moving ? "true" : "false";
  j += ",\"target_angle\":"; j += (int)targetAngleDeg;
  j += ",\"full_circle\":false";
  j += ",\"pos_min\":";   j += ANGLE_MIN;
  j += ",\"pos_max\":";   j += ANGLE_MAX;
  j += ",\"returning\":false";
  j += ",\"cfg\":{\"coarse_step\":"; j += COARSE_STEP_DEG;
  j += ",\"fine_range\":"; j += COARSE_STEP_DEG;
  j += ",\"fine_step\":";  j += FINE_STEP_DEG;
  j += ",\"local_range\":"; j += LOCAL_RANGE_DEG;
  j += ",\"local_step\":"; j += LOCAL_STEP_DEG;
  j += ",\"settle_ms\":";  j += (unsigned long)SETTLE_MS;
  j += ",\"coarse_ms\":";  j += (unsigned long)COARSE_MEASURE_MS;
  j += ",\"fine_ms\":";    j += (unsigned long)FINE_MEASURE_MS;
  j += ",\"verify_ms\":";  j += (unsigned long)VERIFY_MEASURE_MS;
  j += ",\"drop_db\":";    j += String(DROP_DB, 1);
  j += ",\"smooth\":";     j += (SIGNAL_SOURCE == SRC_ROUTER_4G && R4G_SMOOTH) ? "true" : "false";
  j += "}";
  j += ",\"src\":\"";    j += (SIGNAL_SOURCE == SRC_ROUTER_4G) ? "4G" : "ESPNOW"; j += "\"";
  j += ",\"run\":";       j += (unsigned long)runId;
  j += ",\"run_kind\":\""; j += runKind; j += "\"";
  j += ",\"phase\":\"";  j += (ph >= 0) ? ROW_NAMES[ph] : ""; j += "\"";
  j += ",\"step\":";      j += (int)progStep;
  j += ",\"steps\":";     j += (int)progSteps;
  j += ",\"target\":";    j += jnum(chosenAngle, 0);
  j += ",\"aligned\":";   j += (mode == MODE_ALIGNED) ? String(alignedAngle) : String("null");
  j += ",\"sinr\":";      j += String(liveSinr, 1);
  j += ",\"live_ok\":";   j += liveValid ? "true" : "false";
  j += ",\"rssi\":";      j += String(liveAvg, 1);
  j += ",\"loss\":";      j += String(liveLoss, 1);
  j += ",\"peak\":";      j += String(peakRef, 1);
  j += ",\"bat\":";       j += String(batV, 2);
  j += ",\"now\":{\"ok\":"; j += isnan(lastRsrp) ? "false" : "true";
  j += ",\"rsrp\":";      j += jnum(lastRsrp, 1);
  j += ",\"sinr\":";      j += jnum(lastSinr, 1);
  j += ",\"rsrq\":";      j += jnum(lastRsrq, 1);
  j += ",\"age\":";       j += String(age, 1);
  j += "},\"fail_pct\":"; j += String(failPct, 1);
  j += ",\"cell\":\"";   j += cell; j += "\"";
  j += ",\"band\":\"";   j += band; j += "\"";
  j += ",\"progress\":\"";
  j += (mode == MODE_ALIGNING || mode == MODE_LOW_BATTERY) ? progressText : "";
  j += "\"";
  j += ",\"pts\":[";
  for (int i = 0; i < n; i++) {
    if (i) j += ",";
    j += "{\"t\":\""; j += ROW_SHORT[runType[i]];
    j += "\",\"a\":"; j += runPts[i].angle;
    j += ",\"r\":";   j += String(runPts[i].avgRssi, 1);
    j += ",\"s\":";   j += String(runPts[i].sinr, 1);
    j += ",\"q\":";   j += jnum(runPts[i].rsrq, 1);
    j += ",\"l\":";   j += String(runPts[i].lossPct, 1);
    j += ",\"rx\":";  j += runPts[i].received;
    j += ",\"ex\":";  j += runPts[i].expected;
    j += "}";
  }
  j += "],\"ev_total\":"; j += (unsigned long)evT;
  j += ",\"events\":[";
  for (int i = 0; i < evN; i++) {
    int idx = (evH - 1 - i + EV_SIZE) % EV_SIZE;   // newest first
    if (i) j += ",";
    j += "\""; j += evCopy[idx]; j += "\"";
  }
  j += "]}";
  server.send(200, "application/json", j);
}

void handleCsv() {
  server.sendHeader("Content-Disposition", "attachment; filename=beampilot_log.csv");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  server.sendContent(SIGNAL_SOURCE == SRC_ROUTER_4G
    ? "time_s,type,angle_deg,avg_rsrp_dBm,min,max,readings,polls,failed_pct,sinr_dB,rsrq_dB\n"
    : "time_s,type,angle_deg,avg_rssi_dBm,min,max,received,expected,loss_pct,sinr_dB,rsrq_dB\n");

  int start = (logHead - logCount + LOG_SIZE) % LOG_SIZE;
  String chunk;
  chunk.reserve(1200);
  for (int i = 0; i < logCount; i++) {
    LogRow &L = logBuf[(start + i) % LOG_SIZE];
    char line[110];
    snprintf(line, sizeof(line), "%lu,%s,%d,%.1f,%d,%d,%u,%u,%.1f,%.1f,%.1f\n",
             (unsigned long)L.t, ROW_NAMES[L.type], L.angle, L.avg,
             L.mn, L.mx, L.rx, L.ex, L.loss, L.sinr, L.rsrq);
    chunk += line;
    if (chunk.length() > 1000) { server.sendContent(chunk); chunk = ""; }
  }
  if (chunk.length()) server.sendContent(chunk);
  server.sendContent("");
}

void handleRealign() { alignRequested = true; addEvent("Web: re-align requested"); server.send(200, "text/plain", "OK"); }
void handleHome()    { homeRequested  = true; addEvent("Web: go to 0 requested");  server.send(200, "text/plain", "OK"); }

// ---------- Wireless firmware update ----------
void handleUpdatePage() {
  if (!server.authenticate(OTA_USER, OTA_PASS)) return server.requestAuthentication();
  noCache();
  server.send_P(200, "text/html", UPDATE_HTML);
}

// Receives the .bin file in pieces and writes it to flash
void handleUpdateUpload() {
  HTTPUpload &up = server.upload();

  if (up.status == UPLOAD_FILE_START) {
    otaOk = false;
    otaNotHome = false;
    otaAuthFail = !server.authenticate(OTA_USER, OTA_PASS);
    if (otaAuthFail) return;

    // The antenna must be at 0 deg (this runs in the web task, which must
    // not move the motor itself - it asks loop() to go there instead).
    if (moving || currentAngleDeg != 0) {
      otaNotHome = true;
      homeRequested = true;
      return;
    }
    otaInProgress = true;                    // loop() stops all motion
    addEvent("Firmware update started: %s", up.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);

  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (otaAuthFail || otaNotHome) return;
    if (Update.write(up.buf, up.currentSize) != up.currentSize) Update.printError(Serial);

  } else if (up.status == UPLOAD_FILE_END) {
    if (otaAuthFail || otaNotHome) return;
    otaOk = Update.end(true);
    if (otaOk) Serial.printf("Update received: %u bytes\n", up.totalSize);
    else Update.printError(Serial);

  } else if (up.status == UPLOAD_FILE_ABORTED) {
    if (otaNotHome) return;
    Update.abort();
    otaInProgress = false;
    addEvent("Firmware update aborted");
  }
}

// Called after the whole file has arrived
void handleUpdateDone() {
  if (otaNotHome) {
    otaNotHome = false;
    server.send(409, "text/plain",
      "Antenna was not at 0 deg - it is going there now. Wait about 10 s, then upload again.");
    return;
  }
  if (otaAuthFail || !server.authenticate(OTA_USER, OTA_PASS)) {
    otaAuthFail = false;
    otaInProgress = false;
    return server.requestAuthentication();
  }
  bool ok = otaOk && !Update.hasError();
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", ok
    ? "Update OK - restarting. Reconnect to the BeamPilot Wi-Fi in about 10 s."
    : "Update FAILED - check you chose the .ino.bin file, then try again.");
  if (ok) {
    addEvent("Update OK, restarting");
    delay(1000);
    ESP.restart();
  }
  addEvent("Firmware update failed");
  otaInProgress = false;
}

// ---------- Settings (saved in flash) ----------
void loadSettings() {
  prefs.begin("beampilot", true);                // read-only
  SIGNAL_SOURCE = (SignalSource)prefs.getUChar("src", (uint8_t)SIGNAL_SOURCE);
  ROUTER_TYPE   = (RouterType)prefs.getUChar("rt", (uint8_t)ROUTER_TYPE);
  bool hw = (ROUTER_TYPE == RT_HUAWEI);
  ROUTER_SSID      = prefs.getString("ssid",  hw ? HW_SSID      : ZTE_SSID);
  ROUTER_WIFI_PASS = prefs.getString("wpass", hw ? HW_WIFI_PASS : ZTE_WIFI_PASS);
  ROUTER_USER      = prefs.getString("ruser", hw ? HW_USER      : ZTE_USER);
  ROUTER_PASS      = prefs.getString("rpass", hw ? HW_PASS      : ZTE_PASS);
  AP_PASS          = prefs.getString("appass", AP_PASS);
  ANGLE_MIN        = prefs.getInt("amin", DEF_ANGLE_MIN);
  ANGLE_MAX        = prefs.getInt("amax", DEF_ANGLE_MAX);
  prefs.end();
  if (ANGLE_MIN > 0 || ANGLE_MAX < 0 || ANGLE_MAX - ANGLE_MIN < 30 ||
      ANGLE_MIN < -180 || ANGLE_MAX > 180) {
    ANGLE_MIN = DEF_ANGLE_MIN;               // invalid -> safe defaults
    ANGLE_MAX = DEF_ANGLE_MAX;
  }
  if (AP_PASS.length() < 8) AP_PASS = "12345678";
  setupNeeded = (SIGNAL_SOURCE == SRC_ROUTER_4G && ROUTER_SSID.length() == 0);
  Serial.printf("[BOOT]     settings: %s, %s router, Wi-Fi \"%s\", range %d..%d deg\n",
                SIGNAL_SOURCE == SRC_ROUTER_4G ? "4G" : "ESP-NOW",
                ROUTER_TYPE == RT_HUAWEI ? "Huawei" : "ZTE", ROUTER_SSID.c_str(),
                ANGLE_MIN, ANGLE_MAX);
}

// ---------- Saved position (own namespace, kept separate from settings) ----------
// Saved before each move (moving = true, with the target) and after it
// (moving = false). Flash wear is spread by the ESP32's NVS, fine for years.
void savePosition(long steps, long target, bool movingNow) {
  Preferences p;
  if (!p.begin("bppos", false)) return;
  p.putLong("pos", steps);
  p.putLong("tgt", target);
  p.putBool("mv", movingNow);
  p.end();
}

void clearPosition() {
  Preferences p;
  if (!p.begin("bppos", false)) return;
  p.clear();
  p.end();
}

// Called in setup(): restores where the antenna was when switched off
void loadPosition() {
  if (positionReset) {
    clearPosition();
    currentSteps = 0;
    currentAngleDeg = 0;
    addEvent("Position reset by button: antenna is at 0 deg");
    return;
  }
  Preferences p;
  if (!p.begin("bppos", true)) {             // nothing saved yet (first start)
    addEvent("No saved position - antenna assumed at 0 deg");
    return;
  }
  long pos = p.getLong("pos", 0);
  long tgt = p.getLong("tgt", pos);
  bool mv  = p.getBool("mv", false);
  p.end();

  currentSteps    = pos;
  currentAngleDeg = (int)lround((double)pos * 360.0 / STEPS_PER_REV);
  if (mv) {
    int tDeg = (int)lround((double)tgt * 360.0 / STEPS_PER_REV);
    addEvent("Power lost while moving %d->%d deg: position may be off", currentAngleDeg, tDeg);
    addEvent("If needed: point at 0, hold button at power-on <5s");
  } else {
    addEvent("Position restored: %d deg", currentAngleDeg);
  }
}

// Button held while switching on:
//   released before 5 s -> "the antenna is at 0 deg now" (forget saved position)
//   held 5 s            -> factory reset of all settings (also sets position to 0)
void checkFactoryReset() {
  if (digitalRead(BTN_PIN) != LOW) return;
  Serial.println("[BOOT]     button held: release = position reset, 5 s = factory reset");
  uint32_t t0 = millis();
  while (digitalRead(BTN_PIN) == LOW) {
    uint32_t held = millis() - t0;
    if (oledOk) {
      display.clearDisplay();
      display.setTextSize(1);
      display.setCursor(0, 4);
      if (held < 5000) {
        display.println("Release now:");
        display.println(" antenna is at 0 deg");
        display.println("");
        display.println("Keep holding:");
        display.printf(" FACTORY RESET in %lus\n", 5 - held / 1000);
      } else {
        display.println("FACTORY RESET");
        display.println("");
        display.println("Release the button");
      }
      display.display();
    }
    digitalWrite(LED_PIN, (millis() / 100) % 2);
    if (held >= 5000) {
      prefs.begin("beampilot", false);
      prefs.clear();
      prefs.end();
      positionReset = true;
      Serial.println("[BOOT]     settings cleared (factory defaults), position = 0");
      while (digitalRead(BTN_PIN) == LOW) delay(10);
      return;
    }
    delay(50);
  }
  if (millis() - t0 >= 300) {                // ignore a tiny bounce
    positionReset = true;
    Serial.println("[BOOT]     position reset: antenna is at 0 deg");
  }
}

String jsonEsc(const String &in) {
  String o;
  for (unsigned i = 0; i < in.length(); i++) {
    char c = in[i];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c >= 0x20) o += c;
  }
  return o;
}

void handleSettingsPage() {
  if (!server.authenticate(OTA_USER, OTA_PASS)) return server.requestAuthentication();
  noCache();
  server.send_P(200, "text/html", SETTINGS_HTML);
}

// Current settings (passwords are never sent back)
void handleSettingsData() {
  if (!server.authenticate(OTA_USER, OTA_PASS)) return server.requestAuthentication();
  String j = "{\"src\":\"";
  j += (SIGNAL_SOURCE == SRC_ROUTER_4G) ? "1" : "0";
  j += "\",\"rt\":\"";  j += (ROUTER_TYPE == RT_HUAWEI) ? "1" : "0";
  j += "\",\"ssid\":\""; j += jsonEsc(ROUTER_SSID);
  j += "\",\"ruser\":\""; j += jsonEsc(ROUTER_USER);
  j += "\",\"amin\":";   j += ANGLE_MIN;
  j += ",\"amax\":";     j += ANGLE_MAX;
  j += ",\"pos\":";      j += currentAngleDeg;
  j += "}";
  server.send(200, "application/json", j);
}

// List of nearby Wi-Fi networks (takes a few seconds)
void handleScan() {
  if (!server.authenticate(OTA_USER, OTA_PASS)) return server.requestAuthentication();
  int n = WiFi.scanNetworks();
  String j = "[";
  int shown = 0;
  for (int i = 0; i < n && shown < 20; i++) {
    String name = WiFi.SSID(i);
    if (!name.length()) continue;
    bool dup = false;
    for (int k = 0; k < i; k++) if (WiFi.SSID(k) == name) { dup = true; break; }
    if (dup) continue;
    if (shown++) j += ",";
    j += "{\"s\":\""; j += jsonEsc(name); j += "\",\"r\":"; j += WiFi.RSSI(i); j += "}";
  }
  j += "]";
  WiFi.scanDelete();
  server.send(200, "application/json", j);
}

// Save. Empty password fields keep the old value.
void handleSettingsSave() {
  if (!server.authenticate(OTA_USER, OTA_PASS)) return server.requestAuthentication();
  String ap = server.arg("appass");
  if (ap.length() && ap.length() < 8) {
    server.send(400, "text/plain", "Device password must be at least 8 characters");
    return;
  }
  int amin = server.arg("amin").toInt();
  int amax = server.arg("amax").toInt();
  if (amin < -180 || amax > 180 || amin > 0 || amax < 0 || amax - amin < 30) {
    server.send(400, "text/plain",
      "Range must include 0, be within -180..180, and be at least 30 deg wide");
    return;
  }

  prefs.begin("beampilot", false);
  prefs.putInt("amin", amin);
  prefs.putInt("amax", amax);
  prefs.putUChar("src", server.arg("src") == "0" ? SRC_ESPNOW : SRC_ROUTER_4G);
  prefs.putUChar("rt",  server.arg("rt")  == "0" ? RT_ZTE : RT_HUAWEI);
  prefs.putString("ssid",  server.arg("ssid"));
  prefs.putString("ruser", server.arg("ruser"));
  if (server.arg("wpass").length()) prefs.putString("wpass", server.arg("wpass"));
  if (server.arg("rpass").length()) prefs.putString("rpass", server.arg("rpass"));
  if (ap.length())                  prefs.putString("appass", ap);
  prefs.end();

  addEvent("Settings saved - restarting");
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain",
    String("Saved. The antenna returns to 0 deg and the unit restarts. ") +
    "Reconnect to the BeamPilot Wi-Fi in about 20 s" +
    (ap.length() ? " using the NEW device password." : "."));
  restartRequested = true;
}

// =====================================================================
//  Background service (call often)
// =====================================================================
// The web server runs in its own task on core 0, so the dashboard is answered
// even while the motor moves or the router is polled (loop() runs on core 1).
void webTask(void *) {
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/csv", handleCsv);
  server.on("/realign", handleRealign);
  server.on("/home", handleHome);
  server.on("/update", HTTP_GET, handleUpdatePage);
  server.on("/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  server.on("/settings", HTTP_GET, handleSettingsPage);
  server.on("/settings", HTTP_POST, handleSettingsSave);
  server.on("/settings/data", handleSettingsData);
  server.on("/scan", handleScan);
  server.begin();
  for (;;) {
    server.handleClient();
    vTaskDelay(2);
  }
}

void service() {
  updateButton();
  updateLed();

  static uint32_t lastSec = 0, lastBat = 0, lastOled = 0;
  uint32_t now = millis();
  if (now - lastSec  >= 1000) { lastSec = now;  updateLive(); }
  if (now - lastBat  >= 2000) { lastBat = now;  readBattery(); }
  if (now - lastOled >= 300)  { lastOled = now; drawOled(); }
}

// Wait while keeping web/OLED/button alive. Returns false if "go to 0" was requested.
bool waitService(unsigned long ms) {
  uint32_t start = millis();
  while (millis() - start < ms) {
    service();
    if (homeRequested || lowBatTrigger || hardLowTrigger || otaInProgress || restartRequested) return false;
    delay(2);
  }
  return true;
}

// =====================================================================
//  Motor
// =====================================================================
void moveToAngle(int deg) {
  deg = constrain(deg, ANGLE_MIN, ANGLE_MAX);
  long target = lround((double)deg * STEPS_PER_REV / 360.0);
  long n = target - currentSteps;

  if (n != 0) {
    targetAngleDeg = deg;
    moving = true;
    drawOled();
    savePosition(currentSteps, target, true);   // "moving" - in case power fails mid-move

    digitalWrite(DIR_PIN, n > 0 ? HIGH : LOW);
    delayMicroseconds(5);
    long dirStep = (n > 0) ? 1 : -1;
    long total = labs(n);
    for (long i = 0; i < total; i++) {
      long fromEnd = total - 1 - i;
      long edge = (i < fromEnd) ? i : fromEnd;            // distance from start/end
      long d = START_STEP_DELAY_US - edge * RAMP_US_PER_STEP;
      if (d < MIN_STEP_DELAY_US) d = MIN_STEP_DELAY_US;
      digitalWrite(STEP_PIN, HIGH);
      delayMicroseconds(d);
      digitalWrite(STEP_PIN, LOW);
      delayMicroseconds(d);
      currentSteps += dirStep;                 // live position for the dashboard
      if ((i & 255) == 0) yield();
    }
    currentSteps = target;
    moving = false;
    savePosition(currentSteps, target, false);
  }
  currentAngleDeg = deg;
}

// =====================================================================
//  Measurement & search
// =====================================================================
// 4G mode: move, wait for the router's values to catch up, then poll the
// router every R4G_POLL_MS for 'ms' and average RSRP and SINR.
bool measureRouterAt(int angle, unsigned long ms, uint8_t type, Result &r) {
  curPhase = type;
  moveToAngle(angle);
  routerBusy = true;
  bool ok = waitService(SETTLE_MS);

  float sum = 0, sSum = 0, qSum = 0, mn = 0, mx = -200;
  int cnt = 0, polls = 0, qCnt = 0;
  uint32_t start = millis();
  while (ok && millis() - start < ms) {
    uint32_t t0 = millis();
    float rsrp, sinr, rsrq;
    String cell;
    polls++;
    if (routerRead(rsrp, sinr, rsrq, cell)) {
      noteCell(cell);
      sum += rsrp; sSum += sinr; cnt++;
      if (!isnan(rsrq)) { qSum += rsrq; qCnt++; }
      if (cnt == 1 || rsrp < mn) mn = rsrp;
      if (rsrp > mx) mx = rsrp;
    }
    uint32_t used = millis() - t0;
    ok = waitService(used < R4G_POLL_MS ? R4G_POLL_MS - used : 1);
  }
  routerBusy = false;
  if (!ok) return false;

  r.angle    = angle;
  r.received = cnt;
  r.expected = polls;
  if (cnt > 0) {
    r.avgRssi = sum / cnt;
    r.sinr    = sSum / cnt;
    r.rsrq    = qCnt ? qSum / qCnt : NAN;
    r.minRssi = (int)mn;
    r.maxRssi = (int)mx;
    r.lossPct = 100.0f * (polls - cnt) / polls;
  } else {
    r.avgRssi = -127; r.sinr = 0; r.rsrq = NAN; r.minRssi = -127; r.maxRssi = -127; r.lossPct = 100.0f;
  }

  addRow(type, r);
  if (runCount < RUN_SIZE) { runPts[runCount] = r; runType[runCount] = type; runCount++; }
  return true;
}

// Moves to 'angle', waits, measures for 'ms'. Returns false if aborted.
bool measureAt(int angle, unsigned long ms, uint8_t type, Result &r) {
  if (SIGNAL_SOURCE == SRC_ROUTER_4G) return measureRouterAt(angle, ms, type, r);

  curPhase = type;
  moveToAngle(angle);
  if (!waitService(SETTLE_MS)) return false;

  portENTER_CRITICAL(&mux);
  mSum = 0; mCount = 0; mMin = 0; mMax = -127; mFirst = 0; mLast = 0;
  measuring = true;
  portEXIT_CRITICAL(&mux);

  bool ok = waitService(ms);

  portENTER_CRITICAL(&mux);
  measuring = false;
  long sum = mSum; int cnt = mCount; int mn = mMin, mx = mMax;
  uint32_t f = mFirst, l = mLast;
  portEXIT_CRITICAL(&mux);

  if (!ok) return false;

  r.angle = angle;
  r.received = cnt;
  r.sinr = 0;
  r.rsrq = NAN;
  if (cnt > 0) {
    r.avgRssi  = (float)sum / cnt;
    r.minRssi  = mn;
    r.maxRssi  = mx;
    r.expected = (int)(l - f + 1);
    r.lossPct  = 100.0f * (r.expected - cnt) / r.expected;
  } else {
    r.avgRssi = -127; r.minRssi = -127; r.maxRssi = -127;
    r.expected = ms / TX_INTERVAL_MS; r.lossPct = 100.0f;
  }

  addRow(type, r);
  if (runCount < RUN_SIZE) { runPts[runCount] = r; runType[runCount] = type; runCount++; }
  return true;
}

// Score: ESP-NOW = average RSSI with a penalty for packet loss.
//        4G      = average RSRP + 0.3 x SINR, small penalty for failed reads.
float score(const Result &r) {
  if (r.received == 0) return -1000;
  if (SIGNAL_SOURCE == SRC_ROUTER_4G) return r.avgRssi + 0.3f * r.sinr - 0.1f * r.lossPct;
  return r.avgRssi - 0.2f * r.lossPct;
}

// Measures every 'step' degrees from center-range to center+range.
// best.received == 0 means nothing was heard. Returns false if aborted.
// In 4G mode each angle is scored together with its neighbours
// (50% itself + 25% each side), so one lucky reading can't win on its own.
// 'second' (optional) gets the runner-up angle, at least 2 steps away from best.
const int SEARCH_MAX = 40;
bool searchRange(int center, int range, int step, unsigned long ms,
                 uint8_t type, const char *name, Result &best, Result *second) {
  int lo = max(center - range, ANGLE_MIN);
  int hi = min(center + range, ANGLE_MAX);
  int total = (hi - lo) / step + 1;
  if (total > SEARCH_MAX) total = SEARCH_MAX;

  Result res[SEARCH_MAX];
  float  raw[SEARCH_MAX];

  best.received = 0;
  best.avgRssi = -127;
  best.angle = center;
  if (second) { second->received = 0; second->angle = center; }

  // Angles in order lo..hi (smoothing uses this order). They are MEASURED
  // starting from the end nearest to the antenna, so the motor sweeps once.
  int n = 0;
  int angles[SEARCH_MAX];
  for (int a = lo; a <= hi && n < SEARCH_MAX; a += step) angles[n++] = a;
  float pos = currentSteps * 360.0f / STEPS_PER_REV;
  bool fromTop = fabsf(pos - angles[n - 1]) < fabsf(pos - angles[0]);
  for (int k = 0; k < n; k++) {
    int i = fromTop ? n - 1 - k : k;
    snprintf(progressText, sizeof(progressText), "%s %d/%d", name, k + 1, n);
    progStep = k + 1;
    progSteps = n;
    if (!measureAt(angles[i], ms, type, res[i])) return false;
    raw[i] = score(res[i]);
  }

  // Smoothed score (4G only); angles with no reading stay at -1000
  bool smooth = (SIGNAL_SOURCE == SRC_ROUTER_4G) && R4G_SMOOTH;
  float sm[SEARCH_MAX];
  for (int i = 0; i < n; i++) {
    if (res[i].received == 0 || !smooth) { sm[i] = raw[i]; continue; }
    float sum = 0.5f * raw[i], w = 0.5f;
    if (i > 0     && res[i - 1].received > 0) { sum += 0.25f * raw[i - 1]; w += 0.25f; }
    if (i < n - 1 && res[i + 1].received > 0) { sum += 0.25f * raw[i + 1]; w += 0.25f; }
    sm[i] = sum / w;
  }

  int bi = -1;
  for (int i = 0; i < n; i++) if (res[i].received > 0 && (bi < 0 || sm[i] > sm[bi])) bi = i;
  if (bi < 0) return true;                      // nothing heard
  best = res[bi];

  if (second) {
    int si = -1;
    for (int i = 0; i < n; i++) {
      if (res[i].received == 0 || abs(i - bi) < 2) continue;
      if (si < 0 || sm[i] > sm[si]) si = i;
    }
    if (si >= 0) *second = res[si];
  }
  if (smooth) addEvent("%s best %d deg (smoothed %.1f)", name, best.angle, sm[bi]);
  return true;
}

// =====================================================================
//  Alignment logic
// =====================================================================
void enterNoSignal() {
  mode = MODE_NO_SIGNAL;
  curPhase = -1;
  noSignalSince = millis();
  addEvent("No packets at any angle - check transmitter");
  moveToAngle(hasAligned ? alignedAngle : 0);
  resetLive();
}

// Verify at the chosen angle and start holding there.
// 4G mode: if the verify reading is much lower than the search reading
// (a lucky reading during the search), the runner-up angle is verified too
// and the better of the two is kept.
void finishAlignmentChecked(int angle, float searchRssi, const Result *alt) {
  chosenAngle = angle;
  progStep = 1;
  progSteps = 1;
  snprintf(progressText, sizeof(progressText), "Verify %d", angle);
  Result v;
  if (!measureAt(angle, VERIFY_MEASURE_MS, ROW_VERIFY, v)) return;
  if (v.received == 0) { enterNoSignal(); return; }

  if (SIGNAL_SOURCE == SRC_ROUTER_4G && !isnan(searchRssi) && alt && alt->received > 0 &&
      alt->angle != angle && v.avgRssi < searchRssi - R4G_VERIFY_TOL_DB) {
    addEvent("Verify %d deg low (%.1f vs %.1f) - checking %d deg",
             angle, v.avgRssi, searchRssi, alt->angle);
    snprintf(progressText, sizeof(progressText), "Verify %d", alt->angle);
    chosenAngle = alt->angle;
    Result v2;
    if (!measureAt(alt->angle, VERIFY_MEASURE_MS, ROW_VERIFY, v2)) return;
    if (v2.received > 0 && score(v2) > score(v)) {
      v = v2;
      angle = alt->angle;
    } else {
      chosenAngle = angle;
      moveToAngle(angle);                       // first choice was still better
    }
  }

  curPhase = -1;
  peakRef = v.avgRssi;
  alignedAngle = angle;
  hasAligned = true;
  badSeconds = 0;
  mode = MODE_ALIGNED;
  resetLive();
  lastMonLog = millis();
  addEvent("ALIGNED at %d deg, peak %.1f dBm, loss %.0f%%", angle, v.avgRssi, v.lossPct);
}

void runFullAlignment() {
  mode = MODE_ALIGNING;
  runCount = 0;
  runId++;
  runKind = "FULL";
  chosenAngle = NAN;
  addEvent("Full alignment started");

  Result coarse;
  if (!searchRange(ANGLE_MIN, ANGLE_MAX - ANGLE_MIN, COARSE_STEP_DEG, COARSE_MEASURE_MS,
                   ROW_COARSE, "Coarse", coarse, nullptr)) return;
  if (coarse.received == 0) { enterNoSignal(); return; }
  addEvent("Coarse best %d deg (%.1f dBm)", coarse.angle, coarse.avgRssi);

  Result fine, fine2;
  if (!searchRange(coarse.angle, COARSE_STEP_DEG, FINE_STEP_DEG, FINE_MEASURE_MS,
                   ROW_FINE, "Fine", fine, &fine2)) return;
  if (fine.received == 0) { finishAlignmentChecked(coarse.angle, NAN, nullptr); return; }
  addEvent("Fine best %d deg (%.1f dBm)", fine.angle, fine.avgRssi);

  finishAlignmentChecked(fine.angle, fine.avgRssi, &fine2);
}

void runRecovery() {
  float oldPeak = peakRef;
  mode = MODE_ALIGNING;
  runCount = 0;
  runId++;
  runKind = "RECOVERY";
  chosenAngle = NAN;
  addEvent("Link degraded (%.1f vs peak %.1f) - local search",
           liveValid ? liveAvg : -127.0f, oldPeak);

  Result local;
  if (!searchRange(alignedAngle, LOCAL_RANGE_DEG, LOCAL_STEP_DEG, FINE_MEASURE_MS,
                   ROW_LOCAL, "Local", local, nullptr)) return;

  if (local.received == 0 || local.avgRssi < oldPeak - DROP_DB) {
    addEvent("Local search not enough - full sweep");
    runFullAlignment();
    return;
  }

  Result fine, fine2;
  if (!searchRange(local.angle, LOCAL_STEP_DEG, FINE_STEP_DEG, FINE_MEASURE_MS,
                   ROW_FINE, "Fine", fine, &fine2)) return;
  if (fine.received == 0) { finishAlignmentChecked(local.angle, NAN, nullptr); return; }
  finishAlignmentChecked(fine.angle, fine.avgRssi, &fine2);
}

void goHome() {
  homeRequested = false;
  alignRequested = false;
  addEvent("Going to 0 deg, idle");
  curPhase = -1;
  chosenAngle = NAN;
  moveToAngle(0);
  mode = MODE_IDLE;
  resetLive();
}

// ---------- Low-battery cut-off ----------
void enterLowBattery() {
  mode = MODE_LOW_BATTERY;
  alignRequested = false;
  homeRequested = false;
  addEvent("LOW BATTERY: stopping. Download the CSV now");

  if (!hardLowTrigger) {
    snprintf(progressText, sizeof(progressText), "Going to 0 deg...");
    drawOled();
    moveToAngle(0);                          // so 0° is right at next power-on
  }
  digitalWrite(EN_PIN, HIGH);                // motor driver off
  addEvent("Motor driver off");
  lowBatSince = millis();
}

void goToSleep() {
  addEvent("Battery empty - deep sleep. Charge, then power off/on");
  digitalWrite(EN_PIN, HIGH);                // driver off (10k pull-up keeps it off)
  digitalWrite(LED_PIN, LOW);

  if (oledOk) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 8);
    display.println("BATTERY EMPTY");
    display.println("");
    display.println("Charge the battery,");
    display.println("then switch off/on.");
    display.display();
    delay(5000);                             // show the message for 5 s
    display.ssd1306_command(SSD1306_DISPLAYOFF);
  }
  delay(200);
  esp_deep_sleep_start();                    // no wake-up source: sleeps until reset
}

void handleLowBattery() {
  if (hardLowTrigger) { goToSleep(); return; }

  uint32_t elapsed = millis() - lowBatSince;
  if (elapsed >= LOWBAT_GRACE_MS) { goToSleep(); return; }
  snprintf(progressText, sizeof(progressText), "Sleep in %lus",
           (LOWBAT_GRACE_MS - elapsed) / 1000);
}

// Called from loop() while ALIGNED
void monitorTick() {
  static uint32_t seen = 0;
  if (liveTick == seen) return;          // only once per second
  seen = liveTick;
  if (monFilled < MON_AVG_SECONDS) return;

  bool bad = !liveValid || (liveAvg < peakRef - DROP_DB);
  badSeconds = bad ? badSeconds + 1 : 0;

  if (millis() - lastMonLog >= MON_LOG_INTERVAL_MS) {
    lastMonLog = millis();
    Result m;
    m.angle = currentAngleDeg;
    m.avgRssi = liveAvg;
    m.minRssi = 0; m.maxRssi = 0;
    m.received = 0; m.expected = 0;
    m.lossPct = liveLoss;
    m.sinr = liveSinr;
    m.rsrq = (SIGNAL_SOURCE == SRC_ROUTER_4G) ? (float)lastRsrq : NAN;
    addRow(ROW_MONITOR, m);
  }

  if (badSeconds >= DEGRADE_SECONDS) {
    badSeconds = 0;
    runRecovery();
  }
}

// =====================================================================
//  Wi-Fi connection log (shows in Serial Monitor)
//  "joined" then "left" straight away usually means a wrong password.
// =====================================================================
void printMac(const char *what, const uint8_t *m) {
  Serial.printf("[WiFi] %s %02X:%02X:%02X:%02X:%02X:%02X\n",
                what, m[0], m[1], m[2], m[3], m[4], m[5]);
}

void onWiFiEvent(arduino_event_id_t event, arduino_event_info_t info) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_AP_STACONNECTED:
      printMac("Device joined:", info.wifi_ap_staconnected.mac);
      break;
    case ARDUINO_EVENT_WIFI_AP_STADISCONNECTED:
      printMac("Device left:  ", info.wifi_ap_stadisconnected.mac);
      break;
    case ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED:
      Serial.printf("[WiFi] Device got IP %s - connection OK\n",
                    IPAddress(info.wifi_ap_staipassigned.ip.addr).toString().c_str());
      break;
    default:
      break;
  }
}

// =====================================================================
//  Setup & loop
// =====================================================================
void setup() {
  esp_rom_printf("[EARLY] 4 setup() reached\n");
  Serial.begin(115200);

  // 3 quick LED blinks = setup() is running (visible even with no Serial Monitor)
  pinMode(LED_PIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, HIGH); delay(120);
    digitalWrite(LED_PIN, LOW);  delay(120);
  }

  Serial.println("\n\n[BOOT] Beam Pilot firmware v2.5 (PC dashboard data, web task, saved position + range, web settings, 4G ZTE/Huawei, smoothed search, +-135 deg, low-bat cut-off)");

  Serial.println("[BOOT] 1/5 pins");
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BTN_PIN, INPUT_PULLUP);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(EN_PIN, HIGH);                // driver OFF until Wi-Fi has started
                                             // (avoids motor + Wi-Fi current at once)

  // OLED
  Serial.println("[BOOT] 2/5 OLED");
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (oledOk) {
    display.cp437(true);
    display.clearDisplay();
    display.setTextSize(2);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(4, 10);
    display.print("BeamPilot");
    display.setTextSize(1);
    display.setCursor(4, 40);
    display.print("Starting...");
    display.display();
  } else {
    Serial.println("OLED not found - continuing without display");
  }

  // Saved settings (and factory reset if the button is held at power-on)
  checkFactoryReset();
  loadSettings();
  loadPosition();

  // 4G mode: the router's values are slower and noisier -> longer, calmer settings
  if (SIGNAL_SOURCE == SRC_ROUTER_4G) {
    SETTLE_MS         = R4G_SETTLE_MS;
    COARSE_MEASURE_MS = R4G_COARSE_MS;
    FINE_MEASURE_MS   = R4G_FINE_MS;
    VERIFY_MEASURE_MS = R4G_VERIFY_MS;
    FINE_STEP_DEG     = R4G_FINE_STEP_DEG;
    DROP_DB           = R4G_DROP_DB;
    DEGRADE_SECONDS   = R4G_DEGRADE_TICKS;
  }

  Serial.println("[BOOT] 3/5 Wi-Fi");
  WiFi.onEvent(onWiFiEvent);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setTxPower(WIFI_TX_POWER);

  // 4G mode: join the router first; our own "BeamPilot" Wi-Fi must then use
  // the router's channel (the ESP32 has only one radio).
  uint8_t apChannel = CHANNEL;
  if (SIGNAL_SOURCE == SRC_ROUTER_4G) {
    WiFi.setAutoReconnect(true);
    if (!setupNeeded) WiFi.begin(ROUTER_SSID.c_str(), ROUTER_WIFI_PASS.c_str());
    Serial.printf("[BOOT]     joining router \"%s\"", ROUTER_SSID.c_str());
    uint32_t t0 = millis();
    while (!setupNeeded && WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
      delay(250);
      Serial.print(".");
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    }
    if (WiFi.status() == WL_CONNECTED) {
      routerIp  = WiFi.gatewayIP().toString();
      apChannel = (uint8_t)WiFi.channel();
      Serial.printf(" OK, router %s, channel %d, Wi-Fi RSSI %d dBm\n",
                    routerIp.c_str(), apChannel, WiFi.RSSI());
    } else {
      Serial.println(" FAILED (will keep trying in the background)");
    }
  }

  bool apOk = WiFi.softAP(AP_SSID, AP_OPEN ? NULL : AP_PASS.c_str(), apChannel);
  WiFi.setTxPower(WIFI_TX_POWER);            // set again after the AP starts
  Serial.printf("[BOOT]     softAP %s (channel %d)\n", apOk ? "started OK" : "FAILED", apChannel);
  WiFi.setSleep(false);

  if (SIGNAL_SOURCE == SRC_ESPNOW) {
    esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
    Serial.println("[BOOT] 4/5 ESP-NOW");
    if (esp_now_init() != ESP_OK) {
      Serial.println("ESP-NOW init failed");
      while (true) delay(1000);
    }
    esp_now_register_recv_cb(onRecv);
  } else {
    Serial.println("[BOOT] 4/5 4G router signal source (ESP-NOW not used)");
  }

  delay(200);
  digitalWrite(EN_PIN, LOW);                 // now switch the motor driver on (holds position)
  Serial.println("[BOOT]     motor driver enabled");

  Serial.println("[BOOT] 5/5 web server");
  xTaskCreatePinnedToCore(webTask, "web", 12288, NULL, 1, NULL, 0);

  readBattery();
  Serial.println("\n=== Beam Pilot ===");
  Serial.printf("Wi-Fi: %s / %s  ->  http://%s\n", AP_SSID,
                AP_OPEN ? "(no password)" : AP_PASS.c_str(),
                WiFi.softAPIP().toString().c_str());
  if (SIGNAL_SOURCE == SRC_ROUTER_4G) {
    Serial.println("type,time_s,angle_deg,avg_rsrp_dBm,min,max,readings,polls,failed_pct,sinr_dB,rsrq_dB");
    addEvent("Power on, 4G mode. Start position = 0 deg");
    if (setupNeeded) addEvent("SETUP NEEDED: open Settings and enter the router details");
  } else {
    Serial.println("type,time_s,angle_deg,avg_rssi_dBm,min,max,received,expected,loss_pct,sinr_dB,rsrq_dB");
    addEvent("Power on. Start position = 0 deg (pointing at fixed unit)");
  }

  waitService(3000);                         // a moment to step away
}

void loop() {
  service();

  if (otaInProgress) { delay(2); return; }   // don't move while updating

  // After saving settings: return to 0 deg (so 0 is right after restart), then restart
  if (restartRequested) {
    waitService(500);                        // let the "Saved" reply reach the browser
    moveToAngle(0);
    delay(300);
    ESP.restart();
  }

  // Low-battery cut-off has priority over everything else
  if ((lowBatTrigger || hardLowTrigger) && mode != MODE_LOW_BATTERY) {
    enterLowBattery();
    return;
  }
  if (mode == MODE_LOW_BATTERY) {
    alignRequested = false;                  // ignore button / web requests
    homeRequested = false;
    handleLowBattery();
    delay(2);
    return;
  }

  if (homeRequested) { goHome(); return; }

  // 4G mode with no router configured: wait for the user to open Settings
  if (setupNeeded) {
    if (mode != MODE_IDLE) mode = MODE_IDLE;
    alignRequested = false;
    delay(2);
    return;
  }

  if (alignRequested || mode == MODE_STARTUP) {
    alignRequested = false;
    runFullAlignment();
    return;
  }

  if (mode == MODE_ALIGNED) {
    monitorTick();
  } else if (mode == MODE_NO_SIGNAL) {
    // Retry when packets are heard again, or every few minutes
    if ((liveValid && monFilled >= 2) || millis() - noSignalSince >= NO_SIGNAL_RETRY_MS) {
      addEvent("Retrying alignment");
      runFullAlignment();
    }
  }
  delay(2);
}
