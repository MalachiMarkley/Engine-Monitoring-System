/*
  G50 engine monitor: ESP32 + ADS1115 + web server
  Wacker Neuson G50 / John Deere 4045TF290B

  Assumed (not tested here): ESP32 Arduino core 2.0.x or 3.x, Adafruit ADS1X15 library 2.4 or newer.
  Board: "ESP32 Dev Module". Serial 115200.
  Display only: the warnings below do NOT replace the generator's own protections.
  Relays: disabled by default (ENABLE_RELAYS 0). See the RELAY block.
*/
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Adafruit_ADS1X15.h>
#include <math.h>

// ======================= USER SETTINGS =======================
// ---- Wi-Fi ----
const char* WIFI_SSID = "";     // leave "" to start in access-point mode only
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
const char* AP_SSID   = "G50-Monitor";        // fallback access point (address 192.168.4.1)
const char* AP_PASS   = "12345678";      // at least 8 characters
const char* HOSTNAME  = "g50-monitor";        // http://g50-monitor.local

// ---- Optional HTTP basic auth (REQUIRED if ENABLE_RELAYS is 1) ----
#define AUTH_ENABLED 0
const char* AUTH_USER = "admin";
const char* AUTH_PASS = "change-me-too";

// ---- ADS1115 ----
const uint8_t  ADS_ADDR = 0x48;
const uint8_t  SDA_PIN = 21, SCL_PIN = 22;
const uint8_t  SAMPLES = 16;                  // samples averaged per channel
const uint32_t CYCLE_MS = 1000;               // one full read of all 4 channels per second
const float    EMA_ALPHA = 0.30f;             // display smoothing, 1.0 = none

// ---- A0 oil pressure: 0.5-4.5V sensor, 0-100 psi, divider R1 (top) / R2 (bottom) ----
const float R1_OIL = 10000.0f;                // measure your real resistors and enter them
const float R2_OIL = 14400.0f;                // (you wrote 14.4k; original plan was 15k)
const float OIL_V_MIN_FAULT = 0.4f, OIL_V_MAX_FAULT = 4.6f;

// ---- A1 coolant: 3.3V -> R_FIXED -> node(A1) -> NTC sender -> GND ----
const float V_RAIL  = 3.30f;                  // measure your ESP32 3V3 pin and enter it
const float R_FIXED = 3300.0f;
// Calibration points. 0 C and 100 C are YOUR measured sender values (5.46k in ice water,
// 0.37k in boiling water). The 50 C point is INTERPOLATED from those two (beta model),
// not measured: replace CAL_R2 with a real reading in ~50 C water when you can.
const float CAL_T1 = 0.0f,   CAL_R1 = 5460.0f;
const float CAL_T2 = 50.0f,  CAL_R2 = 1150.0f;
const float CAL_T3 = 100.0f, CAL_R3 = 370.0f;

// ---- A2 fuel: 10k series resistor + 3.3V zener at the pin ----
const float FUEL_SERIES = 10000.0f;
const float FUEL_DIV_BOTTOM = 0.0f;           // ohms from A2 to GND, 0 = none
// PLACEHOLDER table: sender-wire volts vs percent. Fill in by reading /raw (or the wire
// with a multimeter) at known fuel levels. Either direction (rising or falling) works.
const int   FUEL_N = 5;
const float FUEL_V[FUEL_N] = {0.50f, 1.00f, 1.50f, 2.00f, 2.50f};
const float FUEL_P[FUEL_N] = {0.0f, 25.0f, 50.0f, 75.0f, 100.0f};

// ---- A3 battery: 0-25V module (5:1) ----
const float BATT_CAL = 1.000f;                // adjust until it matches a multimeter

// ---- Alert thresholds (PLACEHOLDERS: check your engine manual) ----
const float OIL_LOW_PSI = 15.0f;
const float COOLANT_HIGH_C = 105.0f;
const float FUEL_LOW_PCT = 15.0f;
const float BATT_LOW_V = 11.5f, BATT_HIGH_V = 15.0f;
const float RUNNING_V = 13.0f;                // oil-low only evaluated above this (alternator charging)

// ---- RELAYS (future use for lights) ----
// Set to 1 only with AUTH_ENABLED 1. Use a relay module with an opto-isolator or transistor
// driver and its own flyback protection. Do not use relays for anything engine-critical.
#define ENABLE_RELAYS 0
#if ENABLE_RELAYS && !AUTH_ENABLED
#error "Turn on AUTH_ENABLED when ENABLE_RELAYS is 1"
#endif
#if ENABLE_RELAYS
const uint8_t RELAY_PINS[] = {25, 26, 27, 32};   // avoid 21/22 (I2C) and strapping pins 0,2,12,15
const char*   RELAY_NAMES[] = {"Light 1", "Light 2", "Light 3", "Light 4"};
const bool    RELAY_ACTIVE_LOW = true;           // most relay boards switch on when the pin is LOW
const uint8_t RELAY_COUNT = sizeof(RELAY_PINS);
bool relayOn[RELAY_COUNT];
#endif
// ===================== END USER SETTINGS =====================

Adafruit_ADS1115 ads;
WebServer server(80);

bool adsOk = false, apActive = false, shBad = false;
uint32_t lastAdsTry = 0, lastWifiTry = 0, lastPrint = 0, cycleStart = 0;
double shA = 0, shB = 0, shC = 0;

// Sampling state machine (one sample per loop pass so the web server stays responsive)
bool sampling = false;
uint8_t sCh = 0, sN = 0;
int32_t sSum = 0;
float rawCounts[4] = {0, 0, 0, 0}, rawVolts[4] = {0, 0, 0, 0};

// Latest smoothed readings (NAN = no valid reading) and states
float oilPsi = NAN, oilV = NAN, coolC = NAN, coolOhm = NAN, fuelPct = NAN, fuelV = NAN, battV = NAN;
bool fOil = false, fCool = false, fFuel = false, fBatt = false;
bool aOil = false, aCool = false, aFuel = false, aBatt = false;
float mn[4] = {NAN, NAN, NAN, NAN}, mx[4] = {NAN, NAN, NAN, NAN};   // oil, coolant, fuel, battery

// ---------- web page (self-contained, no internet needed) ----------
const char PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>G50 monitor</title>
<style>
:root{--bg:#f4f4f0;--fg:#111;--mut:#555;--card:#fff;--line:#c8c8c0;--ok:#1d6b2f;--warn:#b35a00;--bad:#b3261e;--bar:#0b6e5a}
@media(prefers-color-scheme:dark){:root{--bg:#121414;--fg:#f2f2ee;--mut:#a8aba5;--card:#1d2020;--line:#444946;--ok:#7bd88f;--warn:#ffb454;--bad:#ff8a80;--bar:#5dcaa5}}
body{margin:0;background:var(--bg);color:var(--fg);font:16px/1.5 system-ui,sans-serif}
main{max-width:760px;margin:0 auto;padding:12px}
h1{font-size:20px;margin:6px 0}.m{color:var(--mut);font-size:13px}
.g{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:10px}
.c{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px}
.n{font-size:56px;font-weight:700;line-height:1.05;font-variant-numeric:tabular-nums}.u{font-size:22px;font-weight:500}
.t{display:flex;justify-content:space-between;align-items:center}
.chip{font-size:13px;font-weight:700;padding:2px 10px;border-radius:12px;border:2px solid currentColor}
.ok{color:var(--ok)}.warn{color:var(--warn)}.bad{color:var(--bad)}
.bar{height:10px;background:var(--line);border-radius:5px;overflow:hidden;margin:8px 0 4px}.bar i{display:block;height:100%;background:var(--bar);width:0}
.ban{padding:10px;border-radius:8px;font-weight:700;margin:8px 0;background:var(--bad);color:#fff}
button{font:inherit;padding:6px 14px;border-radius:8px;border:1px solid var(--line);background:var(--card);color:var(--fg)}
details{margin-top:10px}a{color:var(--bar)}
</style></head><body><main>
<h1>G50 engine monitor</h1>
<p class="m">Display only. These warnings don&rsquo;t replace the generator&rsquo;s own protections.</p>
<div class="ban" id="lost" hidden>Connection lost</div><div class="ban" id="ads" hidden>ADS1115 not found</div>
<div class="g" id="g"></div>
<p class="m"><span id="up"></span> &middot; Wi-Fi <span id="rs"></span> dBm &middot; <button id="tb">Switch to &deg;F</button></p>
<div id="rl" hidden><h1>Relays</h1><div id="rb"></div></div>
<details><summary>Calibration help</summary>
<p class="m">Open <a href="/raw">/raw</a> to see the raw ADS1115 volts and counts for A0-A3. Compare them with a multimeter at the ADS1115 pins, then edit the constants at the top of the sketch: resistor values, the three coolant calibration points, the fuel voltage table and the battery correction.</p></details>
</main><script>
const $=i=>document.getElementById(i);let F=0,last=Date.now(),built=0;
const C=[{k:'oil',n:'Oil pressure',v:'oil_psi',u:' psi',lo:0,hi:100,d:0},{k:'coolant',n:'Coolant temp',v:'coolant_c',u:'',lo:0,hi:150,d:0,t:1},
{k:'fuel',n:'Fuel level',v:'fuel_pct',u:' %',lo:0,hi:100,d:0},{k:'batt',n:'Battery',v:'batt_v',u:' V',lo:10,hi:16,d:1}];
const tc=x=>F?x*1.8+32:x;
$('g').innerHTML=C.map(c=>'<div class="c"><div class="t"><b>'+c.n+'</b><span class="chip" id="s'+c.k+'"></span></div><div class="n" id="v'+c.k+'">--</div><div class="bar"><i id="b'+c.k+'"></i></div><div class="m" id="r'+c.k+'"></div></div>').join('');
$('tb').onclick=()=>{F=!F;$('tb').innerHTML=F?'Switch to &deg;C':'Switch to &deg;F'};
function fm(c,x){if(x==null)return'--';if(c.t)x=tc(x);return x.toFixed(c.d)}
function render(d){$('ads').hidden=d.ads_ok;
for(const c of C){const x=d[c.v],f=d.faults[c.k],a=d.alerts[c.k],s=$('s'+c.k);
let cl='ok',tx='OK';if(!d.ads_ok){cl='bad';tx='No data'}else if(f){cl='bad';tx='Sensor fault'}else if(a){cl='warn';tx='Warning'}
s.className='chip '+cl;s.textContent=tx;
const u=c.t?(F?' \u00b0F':' \u00b0C'):c.u;
$('v'+c.k).innerHTML=fm(c,x)+'<span class="u">'+(x==null?'':u)+'</span>';$('v'+c.k).className='n '+cl;
$('b'+c.k).style.width=(x==null?0:Math.max(0,Math.min(100,(x-c.lo)/(c.hi-c.lo)*100)))+'%';
$('r'+c.k).textContent='min '+fm(c,d.min[c.k])+'  max '+fm(c,d.max[c.k])}
const s=d.uptime_s;$('up').textContent='Up '+Math.floor(s/3600)+'h '+Math.floor(s%3600/60)+'m';$('rs').textContent=d.rssi;
if(d.relays){$('rl').hidden=false;if(!built){built=1;$('rb').innerHTML=d.relays.map((r,i)=>'<button id="x'+i+'"></button> ').join('');
d.relays.forEach((r,i)=>$('x'+i).onclick=()=>fetch('/relay?ch='+i+'&state='+(window.R[i]?0:1),{method:'POST'}))}
window.R=d.relays;d.relays.forEach((r,i)=>$('x'+i).textContent=d.relay_names[i]+': '+(r?'ON':'OFF'))}}
async function tick(){try{const r=await fetch('/data',{cache:'no-store'});render(await r.json());last=Date.now()}catch(e){}
$('lost').hidden=Date.now()-last<5000}
setInterval(tick,1000);tick();
</script></body></html>)rawliteral";

// ---------- helpers ----------
String num(float v, int d) { return isnan(v) ? String("null") : String(v, d); }
String tf(bool b) { return b ? "true" : "false"; }
float ema(float prev, float x) { return isnan(prev) ? x : prev + EMA_ALPHA * (x - prev); }
void track(int i, float v) {
  if (isnan(v)) return;
  if (isnan(mn[i]) || v < mn[i]) mn[i] = v;
  if (isnan(mx[i]) || v > mx[i]) mx[i] = v;
}

// Steinhart-Hart coefficients from the three calibration points
void computeSteinhart() {
  double L1 = log(CAL_R1), L2 = log(CAL_R2), L3 = log(CAL_R3);
  double Y1 = 1.0 / (CAL_T1 + 273.15), Y2 = 1.0 / (CAL_T2 + 273.15), Y3 = 1.0 / (CAL_T3 + 273.15);
  double g2 = (Y2 - Y1) / (L2 - L1), g3 = (Y3 - Y1) / (L3 - L1);
  shC = (g3 - g2) / (L3 - L2) / (L1 + L2 + L3);
  shB = g2 - shC * (L1 * L1 + L1 * L2 + L2 * L2);
  shA = Y1 - (shB + shC * L1 * L1) * L1;
  shBad = isnan(shA) || isnan(shB) || isnan(shC) || isinf(shA) || isinf(shB) || isinf(shC);
}

// ---------- conversions ----------
// Oil: ADC volts -> sensor volts -> psi
float oilSensorV(float va) { return va * (R1_OIL + R2_OIL) / R2_OIL; }
float oilPsiFromV(float vs) { return constrain((vs - 0.5f) * 25.0f, 0.0f, 100.0f); }

// Coolant: ADC volts -> NTC ohms -> deg C
float coolantOhmFromV(float va) { return R_FIXED * va / (V_RAIL - va); }
float coolantTempC(float r) {
  double L = log((double)r);
  return (float)(1.0 / (shA + shB * L + shC * L * L * L) - 273.15);
}

// Fuel: ADC volts -> sender-wire volts -> percent (linear interpolation, either direction)
float fuelWireV(float va) { return FUEL_DIV_BOTTOM > 0 ? va * (FUEL_SERIES + FUEL_DIV_BOTTOM) / FUEL_DIV_BOTTOM : va; }
float fuelPercent(float v) {
  for (int i = 0; i < FUEL_N - 1; i++) {
    float a = FUEL_V[i], b = FUEL_V[i + 1];
    float lo = min(a, b), hi = max(a, b);
    if (v >= lo && v <= hi && hi > lo)
      return constrain(FUEL_P[i] + (v - a) / (b - a) * (FUEL_P[i + 1] - FUEL_P[i]), 0.0f, 100.0f);
  }
  int best = 0;                                   // outside the table: use the nearest point
  for (int i = 1; i < FUEL_N; i++) if (fabsf(v - FUEL_V[i]) < fabsf(v - FUEL_V[best])) best = i;
  return FUEL_P[best];
}

// Battery
float battVolts(float va) { return va * 5.0f * BATT_CAL; }

// ---------- ADS1115 ----------
bool adsPing() {
  Wire.beginTransmission(ADS_ADDR);
  return Wire.endTransmission() == 0;
}
void tryBeginAds() {
  lastAdsTry = millis();
  if (ads.begin(ADS_ADDR, &Wire)) {
    ads.setGain(GAIN_ONE);
    ads.setDataRate(RATE_ADS1115_128SPS);
    adsOk = true;
    Serial.println("ADS1115 found at 0x48");
  } else {
    adsOk = false;
    Serial.println("ADS1115 not found, retrying in 5 s");
  }
}

// Called after all four channels have been averaged
void processCycle() {
  float va0 = rawVolts[0], va1 = rawVolts[1], va2 = rawVolts[2], va3 = rawVolts[3];

  // Oil
  float vs = oilSensorV(va0);
  fOil = (vs < OIL_V_MIN_FAULT || vs > OIL_V_MAX_FAULT);
  if (fOil) { oilPsi = NAN; oilV = NAN; } else { oilV = vs; oilPsi = ema(oilPsi, oilPsiFromV(vs)); }

  // Coolant
  fCool = true; coolOhm = NAN; coolC = NAN;
  if (!shBad && va1 > 0.001f && va1 < V_RAIL - 0.01f) {
    float r = coolantOhmFromV(va1);
    if (r >= 100.0f && r <= 100000.0f) {
      float t = coolantTempC(r);
      if (!isnan(t)) { fCool = false; coolOhm = r; coolC = t; }
    }
  }
  static float coolS = NAN;
  if (fCool) coolS = NAN; else { coolS = ema(coolS, coolC); coolC = coolS; }

  // Fuel (no fault test: some senders read near 0V when empty)
  fFuel = false;
  fuelV = fuelWireV(va2);
  fuelPct = ema(fuelPct, fuelPercent(fuelV));

  // Battery
  float vb = battVolts(va3);
  fBatt = (va3 < 0.1f);
  if (fBatt) battV = NAN; else battV = ema(battV, vb);

  // Min / max
  track(0, oilPsi); track(1, coolC); track(2, fuelPct); track(3, battV);

  // Alerts (display only)
  bool running = !isnan(battV) && battV > RUNNING_V;
  aOil = !fOil && running && !isnan(oilPsi) && oilPsi < OIL_LOW_PSI;
  aCool = !fCool && !isnan(coolC) && coolC > COOLANT_HIGH_C;
  aFuel = !isnan(fuelPct) && fuelPct < FUEL_LOW_PCT;
  aBatt = !fBatt && !isnan(battV) && (battV < BATT_LOW_V || battV > BATT_HIGH_V);
}

// One sample per call; returns quickly so the web server keeps running
void sampleStep() {
  if (!adsOk) return;
  if (!sampling) {
    if (millis() - cycleStart < CYCLE_MS) return;
    cycleStart = millis();
    if (!adsPing()) { adsOk = false; Serial.println("ADS1115 lost"); return; }
    sampling = true; sCh = 0; sN = 0; sSum = 0;
  }
  sSum += ads.readADC_SingleEnded(sCh);
  if (++sN >= SAMPLES) {
    rawCounts[sCh] = (float)sSum / SAMPLES;
    rawVolts[sCh] = ads.computeVolts((int16_t)lroundf(rawCounts[sCh]));
    sN = 0; sSum = 0;
    if (++sCh >= 4) { sampling = false; processCycle(); }
  }
}

// ---------- JSON ----------
String buildJson() {
  String s;
  s.reserve(800);
  s = "{\"oil_psi\":" + num(oilPsi, 1) + ",\"oil_v\":" + num(oilV, 3) +
      ",\"coolant_c\":" + num(coolC, 1) + ",\"coolant_ohm\":" + num(coolOhm, 0) +
      ",\"fuel_pct\":" + num(fuelPct, 0) + ",\"fuel_v\":" + num(fuelV, 3) +
      ",\"batt_v\":" + num(battV, 2);
  s += ",\"faults\":{\"oil\":" + tf(fOil) + ",\"coolant\":" + tf(fCool) + ",\"fuel\":" + tf(fFuel) + ",\"batt\":" + tf(fBatt) + "}";
  s += ",\"alerts\":{\"oil\":" + tf(aOil) + ",\"coolant\":" + tf(aCool) + ",\"fuel\":" + tf(aFuel) + ",\"batt\":" + tf(aBatt) + "}";
  s += ",\"min\":{\"oil\":" + num(mn[0], 1) + ",\"coolant\":" + num(mn[1], 1) + ",\"fuel\":" + num(mn[2], 0) + ",\"batt\":" + num(mn[3], 2) + "}";
  s += ",\"max\":{\"oil\":" + num(mx[0], 1) + ",\"coolant\":" + num(mx[1], 1) + ",\"fuel\":" + num(mx[2], 0) + ",\"batt\":" + num(mx[3], 2) + "}";
  s += ",\"uptime_s\":" + String(millis() / 1000) + ",\"rssi\":" + String(apActive ? 0 : WiFi.RSSI()) + ",\"ads_ok\":" + tf(adsOk);
#if ENABLE_RELAYS
  s += ",\"relays\":[";
  for (uint8_t i = 0; i < RELAY_COUNT; i++) s += (i ? "," : "") + tf(relayOn[i]);
  s += "],\"relay_names\":[";
  for (uint8_t i = 0; i < RELAY_COUNT; i++) s += String(i ? ",\"" : "\"") + RELAY_NAMES[i] + "\"";
  s += "]";
#endif
  s += "}";
  return s;
}

// ---------- HTTP handlers ----------
bool authOk() {
#if AUTH_ENABLED
  if (!server.authenticate(AUTH_USER, AUTH_PASS)) { server.requestAuthentication(); return false; }
#endif
  return true;
}
void handleRoot() { if (!authOk()) return; server.send_P(200, "text/html", PAGE); }
void handleData() {
  if (!authOk()) return;
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buildJson());
}
void handleRaw() {
  if (!authOk()) return;
  String s = "{\"ads_ok\":" + tf(adsOk);
  for (int i = 0; i < 4; i++)
    s += ",\"a" + String(i) + "_v\":" + String(rawVolts[i], 4) + ",\"a" + String(i) + "_counts\":" + String(rawCounts[i], 1);
  s += "}";
  server.send(200, "application/json", s);
}
#if ENABLE_RELAYS
void setRelay(uint8_t i, bool on) {
  relayOn[i] = on;
  digitalWrite(RELAY_PINS[i], (on != RELAY_ACTIVE_LOW) ? HIGH : LOW);
}
void handleRelay() {
  if (!authOk()) return;
  int ch = server.arg("ch").toInt(), st = server.arg("state").toInt();
  if (!server.hasArg("ch") || !server.hasArg("state") || ch < 0 || ch >= RELAY_COUNT || (st != 0 && st != 1)) {
    server.send(400, "text/plain", "bad request");
    return;
  }
  setRelay(ch, st == 1);
  server.send(200, "text/plain", "ok");
}
#endif

// ---------- Wi-Fi ----------
void startMdns() {
  MDNS.end();
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
}
void startAp() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  apActive = true;
  lastWifiTry = millis();
  Serial.printf("Access point \"%s\" at %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  startMdns();
}
void startWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setAutoReconnect(true);
  if (strlen(WIFI_SSID) > 0) {
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    uint32_t t = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t < 15000) delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("Wi-Fi connected, IP %s\n", WiFi.localIP().toString().c_str());
    startMdns();
  } else {
    Serial.println("Wi-Fi join failed, starting access point");
    startAp();
  }
}
// Keep retrying the home network while the access point is running
void wifiMaintain() {
  if (!apActive) return;
  if (WiFi.status() == WL_CONNECTED) {
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    apActive = false;
    Serial.printf("Home Wi-Fi joined, IP %s\n", WiFi.localIP().toString().c_str());
    startMdns();
  } else if (strlen(WIFI_SSID) > 0 && millis() - lastWifiTry > 60000) {
    lastWifiTry = millis();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  delay(200);
#if ENABLE_RELAYS
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {    // set the OFF level before enabling the pin
    digitalWrite(RELAY_PINS[i], RELAY_ACTIVE_LOW ? HIGH : LOW);
    pinMode(RELAY_PINS[i], OUTPUT);
    relayOn[i] = false;
  }
#endif
  Wire.begin(SDA_PIN, SCL_PIN);
  tryBeginAds();
  computeSteinhart();
  Serial.printf("Steinhart-Hart A=%.6e B=%.6e C=%.6e%s\n", shA, shB, shC, shBad ? "  (INVALID: check calibration points)" : "");
  startWifi();
  server.on("/", HTTP_GET, handleRoot);
  server.on("/data", HTTP_GET, handleData);
  server.on("/raw", HTTP_GET, handleRaw);
#if ENABLE_RELAYS
  server.on("/relay", HTTP_POST, handleRelay);
#endif
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();
}

void loop() {
  server.handleClient();
  if (!adsOk && millis() - lastAdsTry > 5000) tryBeginAds();
  sampleStep();
  wifiMaintain();
  if (millis() - lastPrint > 2000) {
    lastPrint = millis();
    Serial.printf("oil=%.1f psi (%.3f V)  coolant=%.1f C (%.0f ohm)  fuel=%.0f %% (%.3f V)  batt=%.2f V  ads=%s\n",
                  oilPsi, oilV, coolC, coolOhm, fuelPct, fuelV, battV, adsOk ? "ok" : "NOT FOUND");
  }
}
