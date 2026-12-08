// ESP32-S3 web server showing AM2315C (AHT20) temperature and humidity,
// plus graphs of temperature and humidity over the past 24 hours,
// and thermostat control of a 12 V heater through a MOSFET.
// Open http://bread.local/ (or the IP printed on Serial) in a browser.
//   /data     latest reading and heater status as JSON
//   /history  24 h of one-minute averages as JSON (t, h in hundredths;
//             q = percent of that minute the heater was on)
//   /heater   POST enabled=0|1 and/or target=<deg C> to change the heater
//
// History is kept in RAM, so it starts empty after every reset or power cycle.
// The heater's on/off setting and target temperature are saved in flash and
// survive a reset.
//
// AM2315C wiring (I2C, address 0x38, fixed):
//   Red    (VDD) -> ESP32 3V3   (not 5V: SDA/SCL get pulled up to this supply)
//   Black  (GND) -> ESP32 GND
//   Yellow (SDA) -> ESP32 GPIO 8
//   White  (SCL) -> ESP32 GPIO 9
//   The AM2315C has no pull-up resistors of its own. Fit 4.7k from SDA to 3V3
//   and from SCL to 3V3 unless something else on the bus already has them.
//   A 10 uF capacitor across VDD/GND near the sensor is recommended in the
//   AHT20 data sheet.
// Needs the "Adafruit AHTX0" library (Library Manager).
//
// Heater wiring (see heater-driver.svg):
//   ESP32 GPIO 4 -> 220 ohm -> IRLB8721 gate, 10k gate-to-GND pull-down
//   Heater between +12 V and the MOSFET drain, source to GND
//
// Safety: the heater is switched off if the sensor stops responding, and
// locked off (until re-enabled from the web page) if the temperature passes
// OVERTEMP_C or the heater runs continuously for longer than MAX_ON_MS.
// These do not replace a thermal fuse/thermostat in series with the heater.

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_AHTX0.h>
#include "secrets.h"
#ifndef PAGE_TITLE
#define PAGE_TITLE "Bread Monitor"   // set PAGE_TITLE in secrets.h
#endif

const char *HOSTNAME = "bread";
const unsigned long READ_INTERVAL_MS = 2000;     // sensor read / live display
const unsigned long SAMPLE_INTERVAL_MS = 60000;  // one history point per minute
const size_t HISTORY_LEN = 24UL * 60UL * 60UL * 1000UL / SAMPLE_INTERVAL_MS;  // 1440

// Heater control
const int HEATER_PIN = 4;
const float TARGET_MIN_C = 15.0;      // allowed target range
const float TARGET_MAX_C = 40.0;
const float DEFAULT_TARGET_C = 27.0;  // about 80 F
const float HYSTERESIS_C = 0.5;       // on below target - 0.25, off at target + 0.25
const float OVERTEMP_C = 45.0;        // above this: heater locked off
const unsigned long STALE_MS = 10000;                 // no good reading this long: heater off
const unsigned long MAX_ON_MS = 60UL * 60UL * 1000UL; // continuous on-time limit: locked off

Adafruit_AHTX0 aht;
WebServer server(80);
Preferences prefs;

// Latest reading
float temperatureC = NAN;
float humidityPct = NAN;
bool haveReading = false;
unsigned long lastReadMs = 0;
unsigned long lastGoodReadMs = 0;

// Heater state
bool heaterEnabled = false;          // thermostat switched on by the user
float targetC = DEFAULT_TARGET_C;
bool heaterOn = false;               // MOSFET currently driven on
unsigned long heaterOnSinceMs = 0;
const char *heaterFault = nullptr;   // set when a safety limit trips

// Running sums for the current one-minute average
float tempSum = 0, humSum = 0;
uint16_t sumCount = 0;
uint16_t dutySamples = 0, dutyOn = 0;  // heater on-time within the minute
unsigned long lastSampleMs = 0;

// Ring buffer of one-minute averages. Temperature and humidity are stored in
// hundredths, heater as percent on-time (5 bytes per sample, 1440 samples =
// ~7 KB of RAM)
int16_t tempHistory[HISTORY_LEN];
uint16_t humHistory[HISTORY_LEN];
uint8_t heaterHistory[HISTORY_LEN];
size_t historyHead = 0;   // index where the next sample goes
size_t historyCount = 0;  // number of valid samples

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>)rawliteral" PAGE_TITLE R"rawliteral(</title>
<style>
  :root { color-scheme: light dark; }
  body { font-family: system-ui, sans-serif; margin: 0; padding: 2rem 1rem;
         display: flex; flex-direction: column; align-items: center; }
  h1 { font-weight: 600; margin: 0 0 1.5rem; }
  .cards { display: flex; flex-wrap: wrap; gap: 1rem; justify-content: center; }
  .card { border: 1px solid #8884; border-radius: 12px; padding: 1.25rem 1.5rem;
          min-width: 10rem; text-align: center; }
  .label { font-size: 0.9rem; opacity: 0.7; }
  .value { font-size: 2.4rem; font-variant-numeric: tabular-nums; margin-top: 0.3rem; }
  .value.word { font-size: 1.7rem; line-height: 2.9rem; }
  .unit { font-size: 1rem; opacity: 0.7; margin-left: 0.2rem; }
  .heating { color: #e4572e; }
  .alert { color: #d33; }
  #status { margin-top: 1rem; font-size: 0.85rem; opacity: 0.6; }
  .heater { display: flex; flex-wrap: wrap; gap: 1rem 2rem; align-items: center;
            justify-content: center; margin-top: 1.25rem; }
  .heater label { display: flex; align-items: center; gap: 0.5rem; cursor: pointer; }
  .heater input { width: 1.2rem; height: 1.2rem; }
  .target { display: flex; align-items: center; gap: 0.6rem; }
  .target button { font: inherit; font-size: 1.2rem; width: 2.2rem; height: 2.2rem;
                   border: 1px solid #8886; border-radius: 8px; background: transparent;
                   color: inherit; cursor: pointer; }
  #tv { font-size: 1.3rem; min-width: 4.5rem; text-align: center;
        font-variant-numeric: tabular-nums; }
  .fault { margin-top: 1rem; padding: 0.6rem 1rem; border-radius: 8px; max-width: 34rem;
           background: #d3303018; border: 1px solid #d3303066; }
  .chart { width: 100%; max-width: 760px; margin-top: 2rem; }
  .chart-head { display: flex; justify-content: space-between; align-items: baseline;
                gap: 1rem; }
  .chart h2 { font-size: 1rem; font-weight: 600; margin: 0 0 0.4rem; }
  .readout { font-size: 0.85rem; opacity: 0.75; font-variant-numeric: tabular-nums; }
  .legend { font-size: 0.8rem; opacity: 0.75; margin-top: 0.3rem; }
  .legend span { margin-right: 1rem; white-space: nowrap; }
  svg { width: 100%; height: auto; display: block; touch-action: none; }
  svg text { fill: currentColor; font-size: 11px; opacity: 0.7; }
  .units { display: inline-flex; border: 1px solid #8886; border-radius: 8px;
           overflow: hidden; margin: -0.75rem 0 1.5rem; }
  .units button { font: inherit; font-size: 0.9rem; padding: 0.35rem 0.9rem; border: 0;
                  background: transparent; color: inherit; cursor: pointer; }
  .units button[aria-pressed="true"] { background: #8884; font-weight: 600; }
</style>
</head>
<body>
<h1>)rawliteral" PAGE_TITLE R"rawliteral(</h1>
<div class="units" role="group" aria-label="Temperature unit">
  <button id="uc" type="button">&deg;C</button><button id="uf" type="button">&deg;F</button>
</div>
<div class="cards">
  <div class="card"><div class="label">Temperature</div>
    <div class="value"><span id="t">--</span><span class="unit" id="tu">&deg;C</span></div></div>
  <div class="card"><div class="label">Humidity</div>
    <div class="value"><span id="h">--</span><span class="unit">%</span></div></div>
  <div class="card"><div class="label">Heater</div>
    <div class="value word" id="hs">--</div></div>
</div>
<div class="heater">
  <label><input type="checkbox" id="he"> Heater control on</label>
  <div class="target"><span>Target</span>
    <button id="tm" type="button" aria-label="Lower target">&minus;</button>
    <span id="tv">--</span>
    <button id="tp" type="button" aria-label="Raise target">+</button>
  </div>
</div>
<div class="fault" id="fault" hidden></div>
<div id="status">Connecting&hellip;</div>

<div class="chart">
  <div class="chart-head"><h2>Temperature, last 24 h</h2><span class="readout" id="tr"></span></div>
  <svg id="tc" viewBox="0 0 600 220"></svg>
  <div class="legend"><span style="color:#e4572e">&#9135;&#9135; temperature</span>
    <span style="color:#e4572e">- - - target</span>
    <span style="color:#f0a020">&#9632; heater on-time</span></div>
</div>
<div class="chart">
  <div class="chart-head"><h2>Humidity, last 24 h</h2><span class="readout" id="hr"></span></div>
  <svg id="hc" viewBox="0 0 600 220"></svg>
</div>

<script>
const W = 600, H = 220, L = 44, R = 12, T = 10, B = 26;
const DAY = 24 * 3600 * 1000;
const NS = 'http://www.w3.org/2000/svg';
const $ = id => document.getElementById(id);

function el(name, attrs, text) {
  const e = document.createElementNS(NS, name);
  for (const k in attrs) e.setAttribute(k, attrs[k]);
  if (text !== undefined) e.textContent = text;
  return e;
}

// Fixed vertical axis from lo to hi, with gridlines every `step`.
// Values outside the range are drawn pinned to the top or bottom edge.
// opts.under(svg, xs, ys) draws extra layers beneath the line;
// opts.note(i) adds text to the hover readout for sample i.
function drawChart(svgId, readoutId, values, times, color, unit, lo, hi, step, opts = {}) {
  const svg = $(svgId);
  const readout = $(readoutId);
  svg.replaceChildren();
  const now = Date.now(), x0 = now - DAY;
  const xs = t => L + (t - x0) / DAY * (W - L - R);

  const ys = v => T + (hi - Math.min(hi, Math.max(lo, v))) / (hi - lo) * (H - T - B);

  // Plot area border at the axis limits
  svg.appendChild(el('rect', { x: L, y: T, width: W - L - R, height: H - T - B,
                               fill: 'none', stroke: '#8883' }));

  // Horizontal grid + y labels
  for (let v = Math.ceil(lo / step - 1e-9) * step; v <= hi + 1e-9; v += step) {
    const y = ys(v);
    svg.appendChild(el('line', { x1: L, x2: W - R, y1: y, y2: y, stroke: '#8883' }));
    svg.appendChild(el('text', { x: L - 6, y: y + 4, 'text-anchor': 'end' }, v.toFixed(0)));
  }

  // Vertical grid + time labels every 3 hours on the hour (local time)
  const d = new Date(x0); d.setMinutes(0, 0, 0);
  for (let t = d.getTime() + 3600e3; t <= now; t += 3600e3) {
    const h = new Date(t).getHours();
    if (h % 3) continue;
    const x = xs(t);
    svg.appendChild(el('line', { x1: x, x2: x, y1: T, y2: H - B, stroke: '#8883' }));
    svg.appendChild(el('text', { x: x, y: H - 8, 'text-anchor': 'middle' },
                       String(h).padStart(2, '0') + ':00'));
  }

  if (opts.under) opts.under(svg, xs, ys);

  if (values.length === 0) {
    svg.appendChild(el('text', { x: L + (W - L - R) / 2, y: T + (H - T - B) / 2,
                                 'text-anchor': 'middle' },
                       'No history yet - first point appears after one minute'));
    readout.textContent = '';
    return;
  }

  // Data line
  let path = '';
  values.forEach((v, i) => {
    path += (i ? 'L' : 'M') + xs(times[i]).toFixed(1) + ' ' + ys(v).toFixed(1);
  });
  svg.appendChild(el('path', { d: path, fill: 'none', stroke: color, 'stroke-width': 2,
                               'stroke-linejoin': 'round' }));

  // Hover / touch readout
  const marker = el('circle', { r: 4, fill: color, visibility: 'hidden' });
  const guide = el('line', { y1: T, y2: H - B, stroke: color, 'stroke-opacity': 0.4,
                             visibility: 'hidden' });
  svg.append(guide, marker);

  const fmt = t => new Date(t).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' });
  const latest = () => readout.textContent =
    'now ' + values[values.length - 1].toFixed(1) + ' ' + unit;
  latest();

  svg.onpointermove = e => {
    const r = svg.getBoundingClientRect();
    const t = x0 + ((e.clientX - r.left) / r.width * W - L) / (W - L - R) * DAY;
    let best = 0;
    for (let i = 1; i < times.length; i++)
      if (Math.abs(times[i] - t) < Math.abs(times[best] - t)) best = i;
    const x = xs(times[best]), y = ys(values[best]);
    marker.setAttribute('cx', x); marker.setAttribute('cy', y);
    guide.setAttribute('x1', x); guide.setAttribute('x2', x);
    marker.setAttribute('visibility', 'visible');
    guide.setAttribute('visibility', 'visible');
    readout.textContent = fmt(times[best]) + '  ' + values[best].toFixed(1) + ' ' + unit +
                          (opts.note ? opts.note(best) : '');
  };
  svg.onpointerleave = () => {
    marker.setAttribute('visibility', 'hidden');
    guide.setAttribute('visibility', 'hidden');
    latest();
  };
}

// After the user changes the target, keep showing their value for a moment
// even if a status poll that was already in flight reports the old one.
let editUntil = 0;
function accept(d) {
  if (Date.now() < editUntil && lastNow) d.heater.target = lastNow.heater.target;
  const prevKey = lastNow && (lastNow.heater.enabled + ':' + lastNow.heater.target);
  lastNow = d;
  renderNow();
  // Target line on the graph follows the current setting
  if (prevKey !== d.heater.enabled + ':' + d.heater.target) renderHistory();
}

async function updateNow() {
  try {
    const r = await fetch('/data', { cache: 'no-store' });
    accept(await r.json());
    $('status').textContent = lastNow.ok
      ? 'Updated ' + new Date().toLocaleTimeString()
      : 'Waiting for the first sensor reading';
  } catch (e) {
    $('status').textContent = 'Error: ' + e.message;
  }
}

async function updateHistory() {
  try {
    const r = await fetch('/history', { cache: 'no-store' });
    lastHistory = await r.json();
    lastHistoryAt = Date.now();
    renderHistory();
  } catch (e) {
    console.error(e);
  }
}

async function postHeater(params) {
  try {
    const r = await fetch('/heater', { method: 'POST', body: new URLSearchParams(params) });
    accept(await r.json());
  } catch (e) {
    $('status').textContent = 'Could not change heater: ' + e.message;
  }
}

// Temperature unit: the ESP32 always sends Celsius; conversion happens here.
// The choice is remembered in this browser.
let useF = localStorage.getItem('tempUnit') === 'F';
let lastNow = null, lastHistory = null, lastHistoryAt = 0;
// Temperature graph spans 60-90 F (15.6-32.2 C).
const TEMP_MIN_C = (60 - 32) * 5 / 9, TEMP_MAX_C = (90 - 32) * 5 / 9;
const toUnit = c => useF ? c * 9 / 5 + 32 : c;
const fromUnit = v => useF ? (v - 32) * 5 / 9 : v;
const unitLabel = () => useF ? '°F' : '°C';
const fmtTarget = c => toUnit(c).toFixed(useF ? 0 : 1) + ' ' + unitLabel();

const HEATER_STATES = {
  heating:  ['Heating', 'heating'],
  holding:  ['At target', ''],
  off:      ['Off', ''],
  nosensor: ['No sensor', 'alert'],
  fault:    ['Fault', 'alert'],
};

function renderNow() {
  $('tu').textContent = unitLabel();
  if (!lastNow) return;
  if (lastNow.ok) {
    $('t').textContent = toUnit(lastNow.temperature).toFixed(1);
    $('h').textContent = lastNow.humidity.toFixed(1);
  }
  const ht = lastNow.heater;
  const [text, cls] = HEATER_STATES[ht.state] || [ht.state, ''];
  $('hs').textContent = text;
  $('hs').className = 'value word ' + cls;
  $('he').checked = ht.enabled;
  $('tv').textContent = fmtTarget(ht.target);
  $('fault').hidden = !ht.fault;
  $('fault').textContent = ht.fault
    ? 'Heater switched off: ' + ht.fault + '. Check the setup, then turn heater control back on.'
    : '';
}

function nudgeTarget(dir) {
  if (!lastNow) return;
  const ht = lastNow.heater;
  const step = useF ? 1 : 0.5;
  const v = Math.round(toUnit(ht.target) / step) * step + dir * step;
  ht.target = Math.min(ht.max, Math.max(ht.min, fromUnit(v)));
  editUntil = Date.now() + 3000;
  renderNow();
  renderHistory();
  postHeater({ target: ht.target.toFixed(2) });
}

function renderHistory() {
  const d = lastHistory;
  if (!d) return;
  // Timestamps come from the browser's clock: the ESP32 reports how long ago
  // the newest sample was taken and the spacing between samples.
  const newest = lastHistoryAt - d.age;
  const n = d.t.length;
  const times = d.t.map((_, i) => newest - (n - 1 - i) * d.interval * 1000);
  const q = d.q || [];

  drawChart('tc', 'tr', d.t.map(v => toUnit(v / 100)), times, '#e4572e', unitLabel(),
            toUnit(TEMP_MIN_C), toUnit(TEMP_MAX_C), useF ? 5 : 2, {
    under: (svg, xs, ys) => {
      // Heater on-time per minute, as a shaded strip along the bottom
      if (q.some(v => v > 0)) {
        const base = H - B, strip = 18;
        let p = 'M' + xs(times[0]).toFixed(1) + ' ' + base;
        q.forEach((v, i) => {
          p += 'L' + xs(times[i]).toFixed(1) + ' ' + (base - v / 100 * strip).toFixed(1);
        });
        p += 'L' + xs(times[n - 1]).toFixed(1) + ' ' + base + 'Z';
        svg.appendChild(el('path', { d: p, fill: '#f0a020', 'fill-opacity': 0.5 }));
      }
      // Current target, while heater control is on
      if (lastNow && lastNow.heater.enabled) {
        const y = ys(toUnit(lastNow.heater.target));
        svg.appendChild(el('line', { x1: L, x2: W - R, y1: y, y2: y, stroke: '#e4572e',
                                     'stroke-dasharray': '6 4', 'stroke-opacity': 0.7 }));
      }
    },
    note: i => q[i] ? '  · heater ' + q[i] + '%' : '',
  });
  drawChart('hc', 'hr', d.h.map(v => v / 100), times, '#2e86de', '%', 0, 100, 20);
}

function setUnit(f) {
  useF = f;
  localStorage.setItem('tempUnit', f ? 'F' : 'C');
  $('uc').setAttribute('aria-pressed', String(!f));
  $('uf').setAttribute('aria-pressed', String(f));
  renderNow();
  renderHistory();
}
$('uc').onclick = () => setUnit(false);
$('uf').onclick = () => setUnit(true);
$('he').onchange = () => postHeater({ enabled: $('he').checked ? 1 : 0 });
$('tm').onclick = () => nudgeTarget(-1);
$('tp').onclick = () => nudgeTarget(1);
setUnit(useF);

updateNow();
updateHistory();
setInterval(updateNow, 2000);
setInterval(updateHistory, 60000);
</script>
</body>
</html>
)rawliteral";

// ---------------------------------------------------------------- heater

bool sensorFresh() {
  return haveReading && millis() - lastGoodReadMs < STALE_MS;
}

const char *heaterState() {
  if (heaterFault) return "fault";
  if (!heaterEnabled) return "off";
  if (!sensorFresh()) return "nosensor";
  return heaterOn ? "heating" : "holding";
}

void setHeater(bool on) {
  if (on == heaterOn) return;
  heaterOn = on;
  digitalWrite(HEATER_PIN, on ? HIGH : LOW);
  if (on) heaterOnSinceMs = millis();
  Serial.println(on ? "Heater ON" : "Heater OFF");
}

void tripFault(const char *reason) {
  heaterFault = reason;
  heaterEnabled = false;
  prefs.putBool("enabled", false);  // stay off after a reset too
  setHeater(false);
  Serial.printf("HEATER FAULT: %s\n", reason);
}

// Thermostat with hysteresis plus safety checks. Called after every sensor
// read attempt and after every settings change.
void updateHeater() {
  if (!heaterFault) {
    if (haveReading && temperatureC >= OVERTEMP_C) {
      tripFault("temperature above safety limit");
    } else if (heaterOn && millis() - heaterOnSinceMs >= MAX_ON_MS) {
      tripFault("heater ran too long without reaching the target");
    }
  }

  bool want = heaterOn;
  if (heaterFault || !heaterEnabled || !sensorFresh()) {
    want = false;
  } else if (temperatureC < targetC - HYSTERESIS_C / 2) {
    want = true;
  } else if (temperatureC >= targetC + HYSTERESIS_C / 2) {
    want = false;
  }
  setHeater(want);
}

// ---------------------------------------------------------------- web

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleData() {
  char json[400];
  int n;
  if (haveReading) {
    n = snprintf(json, sizeof(json),
                 "{\"ok\":true,\"temperature\":%.2f,\"humidity\":%.2f,",
                 temperatureC, humidityPct);
  } else {
    n = snprintf(json, sizeof(json), "{\"ok\":false,");
  }
  snprintf(json + n, sizeof(json) - n,
           "\"heater\":{\"enabled\":%s,\"on\":%s,\"target\":%.2f,\"min\":%.1f,\"max\":%.1f,"
           "\"state\":\"%s\",\"fault\":\"%s\"}}",
           heaterEnabled ? "true" : "false", heaterOn ? "true" : "false", targetC,
           TARGET_MIN_C, TARGET_MAX_C, heaterState(), heaterFault ? heaterFault : "");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// POST /heater  enabled=0|1  target=<deg C>   (either or both)
void handleHeater() {
  if (server.hasArg("enabled")) {
    bool en = server.arg("enabled") == "1";
    if (en) heaterFault = nullptr;  // turning it back on acknowledges a fault
    if (en != heaterEnabled) {
      heaterEnabled = en;
      prefs.putBool("enabled", en);
    }
  }
  if (server.hasArg("target") && server.arg("target").length() > 0) {
    float t = constrain(server.arg("target").toFloat(), TARGET_MIN_C, TARGET_MAX_C);
    if (t != targetC) {
      targetC = t;
      prefs.putFloat("target", t);
    }
  }
  updateHeater();
  handleData();
}

// Streams the history as chunked JSON so the full ~20 KB response never has
// to sit in memory at once.
void handleHistory() {
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json", "");

  unsigned long age = historyCount ? millis() - lastSampleMs : 0;
  String chunk;
  chunk.reserve(1100);
  chunk = "{\"interval\":" + String(SAMPLE_INTERVAL_MS / 1000) +
          ",\"age\":" + String(age) + ",\"t\":[";

  for (int series = 0; series < 3; series++) {
    if (series == 1) chunk += "],\"h\":[";
    if (series == 2) chunk += "],\"q\":[";
    for (size_t i = 0; i < historyCount; i++) {
      size_t idx = (historyHead + HISTORY_LEN - historyCount + i) % HISTORY_LEN;
      if (i) chunk += ',';
      if (series == 0) chunk += String(tempHistory[idx]);
      else if (series == 1) chunk += String(humHistory[idx]);
      else chunk += String(heaterHistory[idx]);
      if (chunk.length() > 1000) {
        server.sendContent(chunk);
        chunk = "";
      }
    }
  }
  chunk += "]}";
  server.sendContent(chunk);
  server.sendContent("");  // end of chunked response
}

void handleNotFound() {
  server.send(404, "text/plain", "Not found");
}

// ---------------------------------------------------------------- sensor

void readSensor() {
  // getEvent() starts a measurement and waits for it (about 80 ms).
  // A failed read leaves the old values; after STALE_MS the heater goes off.
  sensors_event_t hum, temp;
  if (!aht.getEvent(&hum, &temp) || isnan(temp.temperature) ||
      isnan(hum.relative_humidity)) {
    Serial.println("Reading failed");
    return;
  }
  temperatureC = temp.temperature;
  humidityPct = hum.relative_humidity;
  haveReading = true;
  lastGoodReadMs = millis();

  tempSum += temperatureC;
  humSum += humidityPct;
  sumCount++;

  Serial.printf("Temp: %.2f °C  Humidity: %.1f %%  Heater: %s\n",
                temperatureC, humidityPct, heaterState());
}

// Stores the averages of the readings taken since the last sample.
void storeSample() {
  if (sumCount > 0) {
    tempHistory[historyHead] = (int16_t)lroundf(tempSum / sumCount * 100.0f);
    humHistory[historyHead] = (uint16_t)lroundf(humSum / sumCount * 100.0f);
    heaterHistory[historyHead] =
        dutySamples ? (uint8_t)((dutyOn * 100UL + dutySamples / 2) / dutySamples) : 0;
    historyHead = (historyHead + 1) % HISTORY_LEN;
    if (historyCount < HISTORY_LEN) historyCount++;
  }
  tempSum = humSum = 0;
  sumCount = 0;
  dutySamples = dutyOn = 0;
}

void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.printf("Connecting to %s", WIFI_SSID);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected, IP address: ");
  Serial.println(WiFi.localIP());
}

void setup() {
  // Heater off before anything else can go wrong
  digitalWrite(HEATER_PIN, LOW);
  pinMode(HEATER_PIN, OUTPUT);

  Serial.begin(115200);
  delay(500);

#ifdef RGB_BUILTIN
  // The onboard RGB LED keeps its last colour until told otherwise (including
  // across a reflash), so switch it off explicitly.
  rgbLedWrite(RGB_BUILTIN, 0, 0, 0);
#endif

  prefs.begin("heater", false);
  heaterEnabled = prefs.getBool("enabled", false);
  targetC = constrain(prefs.getFloat("target", DEFAULT_TARGET_C), TARGET_MIN_C, TARGET_MAX_C);
  Serial.printf("Heater control %s, target %.1f °C\n", heaterEnabled ? "on" : "off", targetC);

  Wire.begin(8, 9);  // SDA, SCL

  delay(100);  // AHT20 needs 100 ms after power-up before it accepts commands
  if (!aht.begin(&Wire)) {
    Serial.println("AM2315C/AHT20 not found - check wiring and pull-ups");
    while (true) delay(1000);  // heater stays off
  }

  connectWiFi();  // heater stays off until this completes

  if (MDNS.begin(HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("mDNS: http://%s.local/\n", HOSTNAME);
  }

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/history", handleHistory);
  server.on("/heater", HTTP_POST, handleHeater);
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.println("HTTP server started");

  readSensor();
  updateHeater();
  lastReadMs = millis();
  lastSampleMs = millis();
}

void loop() {
  server.handleClient();

  unsigned long now = millis();
  if (now - lastReadMs >= READ_INTERVAL_MS) {
    lastReadMs = now;
    readSensor();
    updateHeater();
    dutySamples++;
    if (heaterOn) dutyOn++;
  }
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = now;
    storeSample();
  }
}
