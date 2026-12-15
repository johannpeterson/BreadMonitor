// ESP32-S3 web server showing AM2315C (AHT20) temperature and humidity,
// plus graphs of temperature and humidity over the past 24 hours,
// and control of a 12 V heater through a MOSFET.
// Open http://bread.local/ (or the IP printed on Serial) in a browser.
//   /data     latest reading and heater status as JSON
//   /history  24 h of one-minute averages as JSON (t, h in hundredths, null
//             for a minute with no sensor reading; q = average heater power
//             in that minute, percent)
//   /heater   POST any of: enabled=0|1, target=<deg C>, mode=onoff|pid,
//             kp, ki, kd (PID gains), period=<PWM period, s>, maxpwr=<%>
//
// Heater modes:
//   onoff  Thermostat: full power below target, off above it (0.5 C hysteresis).
//   pid    PID loop sets a power level 0..maxpwr %, applied by slow PWM
//          (time-proportioning): the heater is on for power% of every period.
//          The period (0.1-100 s) only sets how often it switches; the MOSFET
//          doesn't mind fast switching, longer periods give more ripple.
//          Gains: kp in % per C of error, ki in % per C per minute of error,
//          kd in % per (C/min) of temperature rise.
//          Tuning: start with ki = kd = 0 and raise kp until the temperature
//          just starts to oscillate, then halve kp. Then add ki until it
//          settles on the target. kd is rarely needed for a proofing box.
//
// History is kept in RAM, so it starts empty after every reset or power cycle.
// The heater settings (on/off, target, mode, gains, period, max power) are
// saved in flash and survive a reset.
//
// AM2315C wiring (I2C, address 0x38, fixed):
//   Red    (VDD) -> ESP32 3V3   (not 5V: SDA/SCL get pulled up to this supply)
//   Black  (GND) -> ESP32 GND
//   Yellow (SDA) -> ESP32 GPIO 8
//   White  (SCL) -> ESP32 GPIO 9
//   The AM2315C has built-in pull-up resistors, so none are needed on the
//   ESP32 side (extra 4.7k pull-ups are harmless).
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
// OVERTEMP_C, or the heater runs for MAX_ON_MS (continuously in on/off mode,
// at >= 95% of max power in PID mode) without the temperature rising 1 C.
// A separate timer also cuts the heater if these checks stop running for
// CONTROL_TIMEOUT_MS (e.g. loop() hangs in a sensor read or web request).
// These do not replace a thermal fuse/thermostat in series with the heater.

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Wire.h>
#include <esp_timer.h>
#include <driver/gpio.h>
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
const float HYSTERESIS_C = 0.5;       // on/off mode: on below target - 0.25, off at target + 0.25
const float OVERTEMP_C = 45.0;        // above this: heater locked off
const unsigned long STALE_MS = 10000;                 // no good reading this long: heater off
const unsigned long MAX_ON_MS = 60UL * 60UL * 1000UL; // full power this long without warming: locked off
const float STALL_RISE_C = 1.0;       // ...where "warming" means rising this much
const uint32_t CONTROL_TIMEOUT_MS = 10000;            // updateHeater() not run this long: heater off
const uint64_t WATCHDOG_INTERVAL_US = 1000000;        // how often that is checked

// PWM (time-proportioning) and PID defaults; all adjustable from the web page
const float PERIOD_MIN_S = 0.1, PERIOD_MAX_S = 100.0, DEFAULT_PERIOD_S = 10.0;
const uint32_t MIN_PULSE_US = 1000;   // shorter on/off pulses are rounded away
const float DEFAULT_KP = 20.0;        // % power per C below target
const float DEFAULT_KI = 2.0;         // % per C per minute
const float DEFAULT_KD = 0.0;         // % per (C/min)
const float GAIN_MAX = 1000.0;
const float DEFAULT_MAX_POWER = 100.0;
const float D_FILTER = 0.3;           // smoothing of the measured slope for the D term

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
enum HeaterMode : uint8_t { MODE_ONOFF = 0, MODE_PID = 1 };
bool heaterEnabled = false;          // heater control switched on by the user
float targetC = DEFAULT_TARGET_C;
HeaterMode heaterMode = MODE_ONOFF;
float kp = DEFAULT_KP, ki = DEFAULT_KI, kd = DEFAULT_KD;
float periodS = DEFAULT_PERIOD_S;
float maxPowerPct = DEFAULT_MAX_POWER;
float dutyPct = 0;                   // power being applied, percent
bool heaterOn = false;               // dutyPct > 0
unsigned long heaterOnSinceMs = 0;
const char *heaterFault = nullptr;   // set when a safety limit trips

// PID state. iTerm is kept in % so changing ki doesn't make the output jump.
float pTerm = 0, iTerm = 0, dTerm = 0;
float pidSlope = 0;                  // filtered dT/dt, C per minute
float pidLastTemp = NAN;
unsigned long pidLastReadMs = 0;

// "Full power but not warming" check
bool stallTiming = false;
unsigned long stallSinceMs = 0;
float stallStartC = 0;

// PWM: one periodic timer starts each period (pin on), a one-shot timer ends
// the on-time. They run independently of loop(), which blocks during sensor
// reads and web requests.
esp_timer_handle_t pwmPeriodTimer, pwmOffTimer, watchdogTimer;
volatile uint32_t pwmOnUs = 0;       // on-time per period
volatile uint32_t pwmPeriodUs = DEFAULT_PERIOD_S * 1e6;
portMUX_TYPE pwmMux = portMUX_INITIALIZER_UNLOCKED;

// Heater watchdog, also guarded by pwmMux
volatile uint32_t lastControlMs = 0;  // when updateHeater() last ran
volatile bool watchdogTripped = false;

// Running sums for the current one-minute average
float tempSum = 0, humSum = 0;
uint16_t sumCount = 0;
uint16_t dutySamples = 0;              // heater power readings within the minute
float dutySum = 0;
unsigned long lastSampleMs = 0;

// Ring buffer of one-minute averages. Temperature and humidity are stored in
// hundredths, heater as average percent power (5 bytes per sample, 1440 samples =
// ~7 KB of RAM)
// A minute with no good sensor reading is stored as a gap (sent as null), so
// samples are always exactly one minute apart.
const int16_t TEMP_GAP = INT16_MIN;
const uint16_t HUM_GAP = UINT16_MAX;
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
  .heater select { font: inherit; padding: 0.2rem 0.4rem; border-radius: 6px; }
  .tuning { margin-top: 1rem; max-width: 34rem; width: 100%; }
  .tuning summary { cursor: pointer; text-align: center; opacity: 0.8; }
  .tuning form { display: grid; grid-template-columns: auto 6rem auto; gap: 0.5rem 0.75rem;
                 align-items: center; justify-content: center; margin-top: 0.75rem; }
  .tuning input { font: inherit; width: 100%; box-sizing: border-box; }
  .tuning .hint { font-size: 0.8rem; opacity: 0.65; }
  .tuning button { grid-column: 1 / -1; justify-self: center; font: inherit;
                   padding: 0.3rem 1.2rem; border-radius: 8px; border: 1px solid #8886;
                   background: transparent; color: inherit; cursor: pointer; }
  #pid { text-align: center; margin-top: 0.6rem; }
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
  <label>Mode <select id="hm"><option value="onoff">On/off</option>
    <option value="pid">PID</option></select></label>
  <div class="target"><span>Target</span>
    <button id="tm" type="button" aria-label="Lower target">&minus;</button>
    <span id="tv">--</span>
    <button id="tp" type="button" aria-label="Raise target">+</button>
  </div>
</div>
<details class="tuning">
  <summary>PID tuning</summary>
  <form id="tf">
    <label for="kp">Kp</label><input id="kp" type="number" min="0" step="any">
      <span class="hint">% power per &deg;C below target</span>
    <label for="ki">Ki</label><input id="ki" type="number" min="0" step="any">
      <span class="hint">% per &deg;C per minute</span>
    <label for="kd">Kd</label><input id="kd" type="number" min="0" step="any">
      <span class="hint">% per &deg;C/min of rise</span>
    <label for="per">PWM period</label><input id="per" type="number" min="0.1" max="100" step="any">
      <span class="hint">seconds (0.1&ndash;100)</span>
    <label for="mp">Max power</label><input id="mp" type="number" min="0" max="100" step="any">
      <span class="hint">%</span>
    <button type="submit">Save</button>
  </form>
  <div class="readout" id="pid"></div>
</details>
<div class="fault" id="fault" hidden></div>
<div id="status">Connecting&hellip;</div>

<div class="chart">
  <div class="chart-head"><h2>Temperature, last 24 h</h2><span class="readout" id="tr"></span></div>
  <svg id="tc" viewBox="0 0 600 220"></svg>
  <div class="legend"><span style="color:#e4572e">&#9135;&#9135; temperature</span>
    <span style="color:#e4572e">- - - target</span>
    <span style="color:#f0a020">&#9632; heater power</span></div>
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

  if (!values.some(v => v !== null)) {
    svg.appendChild(el('text', { x: L + (W - L - R) / 2, y: T + (H - T - B) / 2,
                                 'text-anchor': 'middle' },
                       'No history yet - first point appears after one minute'));
    readout.textContent = '';
    return;
  }

  // Data line
  let path = '';
  // Data line; null values (no sensor reading that minute) break the line
  let pen = 'M';
  values.forEach((v, i) => {
    if (v === null) { pen = 'M'; return; }
    path += pen + xs(times[i]).toFixed(1) + ' ' + ys(v).toFixed(1);
    pen = 'L';
  });
  svg.appendChild(el('path', { d: path, fill: 'none', stroke: color, 'stroke-width': 2,
                               'stroke-linejoin': 'round' }));

  // Hover / touch readout
  const marker = el('circle', { r: 4, fill: color, visibility: 'hidden' });
  const guide = el('line', { y1: T, y2: H - B, stroke: color, 'stroke-opacity': 0.4,
                             visibility: 'hidden' });
  svg.append(guide, marker);

  const fmt = t => new Date(t).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' });
  let last = values.length - 1;
  while (values[last] === null) last--;
  const latest = () => readout.textContent =
    (last === values.length - 1 ? 'now ' : 'last ' + fmt(times[last]) + '  ') +
    values[last].toFixed(1) + ' ' + unit;
  latest();

  svg.onpointermove = e => {
    const r = svg.getBoundingClientRect();
    const t = x0 + ((e.clientX - r.left) / r.width * W - L) / (W - L - R) * DAY;
    let best = last;
    for (let i = 0; i < times.length; i++)
      if (values[i] !== null && Math.abs(times[i] - t) < Math.abs(times[best] - t)) best = i;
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
let tuningDirty = false;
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
  const pidOn = ht.mode === 'pid' && ht.state === 'heating';
  $('hs').textContent = pidOn ? text + ' ' + ht.duty.toFixed(0) + '%' : text;
  $('hs').className = 'value word ' + cls;
  $('he').checked = ht.enabled;
  if (document.activeElement !== $('hm')) $('hm').value = ht.mode;
  // Tuning fields: don't overwrite while the user is editing them
  if (!tuningDirty) {
    $('kp').value = ht.kp; $('ki').value = ht.ki; $('kd').value = ht.kd;
    $('per').value = ht.period; $('mp').value = ht.maxpwr;
  }
  $('pid').textContent = ht.mode === 'pid' && ht.enabled
    ? 'Power ' + ht.duty.toFixed(1) + '%  =  P ' + ht.p.toFixed(1) + ' + I ' + ht.i.toFixed(1) +
      ' + D ' + ht.d.toFixed(1) + '  (limited to 0\u2013' + ht.maxpwr + '%)'
    : 'Live P/I/D values appear here while PID mode is running.';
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

  drawChart('tc', 'tr', d.t.map(v => v === null ? null : toUnit(v / 100)), times, '#e4572e', unitLabel(),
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
    note: i => q[i] ? '  · heater ' + q[i] + '% power' : '',
  });
  drawChart('hc', 'hr', d.h.map(v => v === null ? null : v / 100), times, '#2e86de', '%', 0, 100, 20);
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
$('hm').onchange = () => postHeater({ mode: $('hm').value });
$('tf').oninput = () => { tuningDirty = true; };
$('tf').onsubmit = e => {
  e.preventDefault();
  tuningDirty = false;
  postHeater({ kp: $('kp').value, ki: $('ki').value, kd: $('kd').value,
               period: $('per').value, maxpwr: $('mp').value });
};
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

// -- PWM output

// Timer callbacks run in the esp_timer task. gpio_set_level is a plain
// register write, safe inside the critical section.
void pwmOffCb(void *) {
  gpio_set_level((gpio_num_t)HEATER_PIN, 0);
}

void pwmPeriodCb(void *) {
  portENTER_CRITICAL(&pwmMux);
  uint32_t on = pwmOnUs, per = pwmPeriodUs;
  gpio_set_level((gpio_num_t)HEATER_PIN, on ? 1 : 0);
  portEXIT_CRITICAL(&pwmMux);
  if (on && on < per) {
    esp_timer_stop(pwmOffTimer);  // normally already expired
    esp_timer_start_once(pwmOffTimer, on);
  }
}

// Cuts the heater if updateHeater() has stopped running. Without this the PWM
// timers would keep applying the last power level while loop() is stuck.
// Zeroing pwmOnUs keeps it off until updateHeater() runs again.
void watchdogCb(void *) {
  portENTER_CRITICAL(&pwmMux);
  if (pwmOnUs && (uint32_t)millis() - lastControlMs >= CONTROL_TIMEOUT_MS) {
    pwmOnUs = 0;
    gpio_set_level((gpio_num_t)HEATER_PIN, 0);
    watchdogTripped = true;
  }
  portEXIT_CRITICAL(&pwmMux);
}

// Starts a fresh period now (used when the heater turns on or the period changes).
void pwmRestart() {
  esp_timer_stop(pwmPeriodTimer);
  esp_timer_stop(pwmOffTimer);
  pwmPeriodCb(nullptr);
  esp_timer_start_periodic(pwmPeriodTimer, pwmPeriodUs);
}

uint32_t onTimeUs(float pct, uint32_t per) {
  uint32_t on = (uint32_t)(per * (pct / 100.0f) + 0.5f);
  if (on < MIN_PULSE_US) return 0;
  if (per - on < MIN_PULSE_US) return per;
  return on;
}

// Sets the heater power. Lower power takes effect at the next period;
// off and turning on from off take effect immediately.
void setDuty(float pct) {
  pct = constrain(pct, 0.0f, 100.0f);
  uint32_t per = pwmPeriodUs;
  uint32_t on = onTimeUs(pct, per);
  portENTER_CRITICAL(&pwmMux);
  bool wasOff = pwmOnUs == 0;
  pwmOnUs = on;
  if (!on) gpio_set_level((gpio_num_t)HEATER_PIN, 0);
  portEXIT_CRITICAL(&pwmMux);
  if (!on) esp_timer_stop(pwmOffTimer);
  else if (wasOff) pwmRestart();

  dutyPct = on * 100.0f / per;
  bool nowOn = on > 0;
  if (nowOn != heaterOn) {
    heaterOn = nowOn;
    if (nowOn) heaterOnSinceMs = millis();
    Serial.println(nowOn ? "Heater ON" : "Heater OFF");
  }
}

void setPeriod(float s) {
  periodS = s;
  portENTER_CRITICAL(&pwmMux);
  pwmPeriodUs = (uint32_t)(s * 1e6f + 0.5f);
  pwmOnUs = onTimeUs(dutyPct, pwmPeriodUs);
  portEXIT_CRITICAL(&pwmMux);
  pwmRestart();
}

// -- PID

void pidReset() {
  pTerm = iTerm = dTerm = 0;
  pidSlope = 0;
  pidLastTemp = NAN;
}

// Returns the power (0..maxPowerPct). The I and D terms only advance when a
// new reading has arrived, so extra calls (e.g. after a settings change) just
// recompute the output.
float pidCompute() {
  float e = targetC - temperatureC;
  if (lastGoodReadMs != pidLastReadMs) {
    if (!isnan(pidLastTemp)) {
      float dtMin = (lastGoodReadMs - pidLastReadMs) / 60000.0f;
      float slope = (temperatureC - pidLastTemp) / dtMin;
      pidSlope += D_FILTER * (slope - pidSlope);
      // Anti-windup: don't integrate further into saturation
      float trial = iTerm + ki * e * dtMin;
      float out = kp * e + trial - kd * pidSlope;
      if (!((out > maxPowerPct && e > 0) || (out < 0 && e < 0))) iTerm = trial;
    }
    pidLastTemp = temperatureC;
    pidLastReadMs = lastGoodReadMs;
  }
  iTerm = constrain(iTerm, 0.0f, maxPowerPct);
  pTerm = kp * e;
  dTerm = -kd * pidSlope;
  return constrain(pTerm + iTerm + dTerm, 0.0f, maxPowerPct);
}

// -- control

void tripFault(const char *reason) {
  heaterFault = reason;
  heaterEnabled = false;
  prefs.putBool("enabled", false);  // stay off after a reset too
  setDuty(0);
  pidReset();
  stallTiming = false;
  Serial.printf("HEATER FAULT: %s\n", reason);
}

void checkSafety() {
  if (heaterFault) return;
  if (haveReading && temperatureC >= OVERTEMP_C) {
    tripFault("temperature above safety limit");
    return;
  }
  // Running flat out for MAX_ON_MS without the temperature rising
  // STALL_RISE_C means the heater or the sensor isn't where it should be.
  bool flatOut = heaterOn && sensorFresh() &&
                 (heaterMode == MODE_ONOFF || dutyPct >= 0.95f * maxPowerPct);
  if (!flatOut) {
    stallTiming = false;
  } else if (!stallTiming || temperatureC - stallStartC >= STALL_RISE_C) {
    stallTiming = true;
    stallSinceMs = millis();
    stallStartC = temperatureC;
  } else if (millis() - stallSinceMs >= MAX_ON_MS) {
    tripFault("heater ran at full power for an hour without warming up");
  }
}

// Called after every sensor read attempt and after every settings change.
void updateHeater() {
  portENTER_CRITICAL(&pwmMux);
  lastControlMs = millis();
  bool tripped = watchdogTripped;
  watchdogTripped = false;
  portEXIT_CRITICAL(&pwmMux);
  if (tripped) {
    // The output is already off; bring dutyPct/heaterOn back in line with it
    Serial.println("Heater was cut off: control loop stalled");
    setDuty(0);
    pidReset();
    stallTiming = false;
  }
  checkSafety();
  if (heaterFault || !heaterEnabled || !sensorFresh()) {
    pidReset();
    setDuty(0);
    return;
  }
  if (heaterMode == MODE_PID) {
    setDuty(pidCompute());
  } else {
    pidReset();
    if (temperatureC < targetC - HYSTERESIS_C / 2) setDuty(100);
    else if (temperatureC >= targetC + HYSTERESIS_C / 2) setDuty(0);
  }
}

// ---------------------------------------------------------------- web

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleData() {
  char json[768];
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
           "\"state\":\"%s\",\"fault\":\"%s\",\"mode\":\"%s\",\"duty\":%.1f,"
           "\"kp\":%g,\"ki\":%g,\"kd\":%g,\"period\":%g,\"maxpwr\":%g,"
           "\"p\":%.1f,\"i\":%.1f,\"d\":%.1f}}",
           heaterEnabled ? "true" : "false", heaterOn ? "true" : "false", targetC,
           TARGET_MIN_C, TARGET_MAX_C, heaterState(), heaterFault ? heaterFault : "",
           heaterMode == MODE_PID ? "pid" : "onoff", dutyPct,
           kp, ki, kd, periodS, maxPowerPct, pTerm, iTerm, dTerm);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// Reads a numeric form field, clamps it, and saves it to flash under the
// same name. Returns true if the value changed.
bool floatArg(const char *name, float &var, float lo, float hi) {
  if (!server.hasArg(name) || server.arg(name).length() == 0) return false;
  float v = constrain(server.arg(name).toFloat(), lo, hi);
  if (v == var) return false;
  var = v;
  prefs.putFloat(name, v);
  return true;
}

// POST /heater  any of: enabled=0|1  target=<deg C>  mode=onoff|pid
//               kp ki kd  period=<s>  maxpwr=<%>
void handleHeater() {
  if (server.hasArg("enabled")) {
    bool en = server.arg("enabled") == "1";
    if (en) heaterFault = nullptr;  // turning it back on acknowledges a fault
    if (en != heaterEnabled) {
      heaterEnabled = en;
      prefs.putBool("enabled", en);
    }
  }
  floatArg("target", targetC, TARGET_MIN_C, TARGET_MAX_C);
  if (server.hasArg("mode")) {
    String m = server.arg("mode");
    HeaterMode nm = m == "pid" ? MODE_PID : m == "onoff" ? MODE_ONOFF : heaterMode;
    if (nm != heaterMode) {
      heaterMode = nm;
      prefs.putUChar("mode", nm);
      pidReset();
    }
  }
  floatArg("kp", kp, 0, GAIN_MAX);
  floatArg("ki", ki, 0, GAIN_MAX);
  floatArg("kd", kd, 0, GAIN_MAX);
  floatArg("maxpwr", maxPowerPct, 0, 100);
  if (floatArg("period", periodS, PERIOD_MIN_S, PERIOD_MAX_S)) setPeriod(periodS);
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
      if (series == 0) {
        if (tempHistory[idx] == TEMP_GAP) chunk += "null";
        else chunk += String(tempHistory[idx]);
      } else if (series == 1) {
        if (humHistory[idx] == HUM_GAP) chunk += "null";
        else chunk += String(humHistory[idx]);
      }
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

  Serial.printf("Temp: %.2f °C  Humidity: %.1f %%  Heater: %s %.0f%%",
                temperatureC, humidityPct, heaterState(), dutyPct);
  if (heaterMode == MODE_PID && heaterEnabled)
    Serial.printf("  (P %.1f + I %.1f + D %.1f)", pTerm, iTerm, dTerm);
  Serial.println();
}

// Stores the averages of the readings taken since the last sample. Called
// exactly once a minute; with no good readings in the minute it stores a gap,
// so the spacing (and the "age" reported by /history) stays correct.
void storeSample() {
  if (sumCount > 0) {
    tempHistory[historyHead] = (int16_t)lroundf(tempSum / sumCount * 100.0f);
    humHistory[historyHead] = (uint16_t)lroundf(humSum / sumCount * 100.0f);
  } else {
    tempHistory[historyHead] = TEMP_GAP;
    humHistory[historyHead] = HUM_GAP;
  }
  heaterHistory[historyHead] = dutySamples ? (uint8_t)lroundf(dutySum / dutySamples) : 0;
  historyHead = (historyHead + 1) % HISTORY_LEN;
  if (historyCount < HISTORY_LEN) historyCount++;
  tempSum = humSum = 0;
  sumCount = 0;
  dutySamples = 0;
  dutySum = 0;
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
  heaterMode = prefs.getUChar("mode", MODE_ONOFF) == MODE_PID ? MODE_PID : MODE_ONOFF;
  kp = constrain(prefs.getFloat("kp", DEFAULT_KP), 0.0f, GAIN_MAX);
  ki = constrain(prefs.getFloat("ki", DEFAULT_KI), 0.0f, GAIN_MAX);
  kd = constrain(prefs.getFloat("kd", DEFAULT_KD), 0.0f, GAIN_MAX);
  maxPowerPct = constrain(prefs.getFloat("maxpwr", DEFAULT_MAX_POWER), 0.0f, 100.0f);
  periodS = constrain(prefs.getFloat("period", DEFAULT_PERIOD_S), PERIOD_MIN_S, PERIOD_MAX_S);
  Serial.printf("Heater control %s, target %.1f °C, mode %s\n", heaterEnabled ? "on" : "off",
                targetC, heaterMode == MODE_PID ? "PID" : "on/off");
  Serial.printf("PID kp %g ki %g kd %g, PWM period %g s, max power %g %%\n",
                kp, ki, kd, periodS, maxPowerPct);

  esp_timer_create_args_t ta = {};
  ta.callback = pwmPeriodCb;
  ta.name = "pwm_period";
  esp_timer_create(&ta, &pwmPeriodTimer);
  ta.callback = pwmOffCb;
  ta.name = "pwm_off";
  esp_timer_create(&ta, &pwmOffTimer);
  ta.callback = watchdogCb;
  ta.name = "heater_wdt";
  // Without a working watchdog, stop here with the heater off
  if (esp_timer_create(&ta, &watchdogTimer) != ESP_OK ||
      esp_timer_start_periodic(watchdogTimer, WATCHDOG_INTERVAL_US) != ESP_OK) {
    Serial.println("Could not start the heater watchdog");
    while (true) delay(1000);
  }
  setPeriod(periodS);  // starts the PWM timers with the heater off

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
    dutySum += dutyPct;
  }
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = now;
    storeSample();
  }
}
