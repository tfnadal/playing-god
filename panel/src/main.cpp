// Gizmo - CONTROL PANEL (Seeed XIAO ESP32-S3). Phase 5: inputs -> panel state message, sent to the umbrella over
// ESP-NOW (and printed on USB serial). "WIND RETURN" / "WIND DONE" come back from the umbrella to relight the candle.
//
//   MAX4466 mic      OUT -> D0      blow = WIND (candle goes out)
//   TEMT6000         SIG -> D1      light above the room's ambient = SUN %
//   Rotary encoder   A -> D2, B -> D4, middle C -> GND (no 3V3: internal pull-ups)   angle = RAIN zone 1-8
//   Candle LED (+220R) -> D3
//
// Every state change, and once a second (heartbeat), it "sends":   P sun=45 zone=3 wind=1
//
// Serial commands (type + Enter):
//   p  status            c  ambient light = now (sun 0 %)      t  30 s mic test + calibration (saved in flash)
//   WIND RETURN / WIND DONE   pretend the umbrella sent it (to test the candle without the umbrella)
//   OVERRIDES for testing without touching the panel:  s 45 / s (sun back to sensor)   r 5 / r (zone back to knob)
//                                                      w   fake a blow
//   DEBUG    d  raw values every 250 ms   m  mic CSV   x  raw ADC dump   l  candle LED test (off / on / normal)

#include <Arduino.h>
#include "mic.h"
#include "panel_logic.h"
#include "protocol.h"
#include "gizmo_link.h"

// ================= SETTINGS =================
const int LIGHT_PIN = D1, ENC_A_PIN = D2, ENC_B_PIN = D4, LED_PIN = D3;

// sun
const int      LIGHT_MAX_RAW   = 2500;   // raw reading that = 100 % (a torch / lamp right on the sensor; tune with d)
const float    SUN_SMOOTH      = 0.3;    // 0-1 per loop: lower = steadier but slower to follow the light
const int      SUN_SEND_STEP   = 2;      // send when the sun % moves at least this much (stops ADC noise spamming)
const uint32_t AMBIENT_MS      = 1000;   // ambient light is averaged over this long (at boot and with c)

// rain
const int      CLICKS_PER_TURN = 20;     // detents in one full turn of the knob
const int      STEPS_PER_CLICK = 4;      // quadrature steps per detent (try 2 if one click moves 2 zones' worth)
const bool     ENC_REVERSE     = false;  // true if turning clockwise counts down the zones

// wind / candle
const float    BLOW_PCT        = 50;     // % of the calibrated (held) blow that counts as blowing...
const uint32_t BLOW_MS         = 500;    // ...held this long (ignores claps and taps)...
const float    MIN_STEADY      = 0.35;   // ...in windows at least this steady (0-1). Bumps/knocks are ~0-0.2, blowing
                                         //    ~0.5-1. Raise if bumps still count, lower if real blows get rejected (see d)
const float    MIC_SMOOTH      = 0.5;    // 0-1 per mic window (same as the tested panel code)
const uint32_t OUT_TIMEOUT_MS  = 15000;  // candle out with no "WIND RETURN" for this long -> relights anyway
const uint32_t FADE_MS         = 4000;   // candle fade-up time: set to about how long the ribs take to return to open
const uint32_t RELIGHT_TIMEOUT_MS = 15000;  // relighting with no "WIND DONE" for this long -> fully lit anyway

// messages
const uint32_t HEARTBEAT_MS    = 1000;   // full state re-sent this often even with no change

// ================= STATE =================
// encoder (quadrature state machine: invalid jumps from contact bounce count as 0, so no debounce needed)
volatile long    encSteps = 0;
volatile uint8_t encState = 0;
void IRAM_ATTR onEnc() {
  static const int8_t table[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
  encState = ((encState << 2) | (digitalRead(ENC_A_PIN) << 1) | digitalRead(ENC_B_PIN)) & 0x0F;
  encSteps += table[encState];
}

int   ambient = 0;            // raw light reading that = sun 0 %
int   lightRaw = 0;
float sunSmooth = -1;         // -1 = not started yet
float windPct = 0;
int   sunOverride = -1, zoneOverride = -1;   // -1 = use the real input
bool  fakeBlow = false;
int   ledTest = 0;            // 0 normal, 1 forced off, 2 forced on
bool  dbg = false;

BlowDetector blow;
Candle       candle;
PanelState   sent = {-1, -1, false};   // last state sent (-1 = nothing yet, forces the first send)
uint32_t     lastSendMs = 0;

// ================= INPUTS =================
int readAvg(int pin, int n = 8) { long s = 0; for (int i = 0; i < n; i++) s += analogRead(pin); return s / n; }

void calibrateAmbient() {
  long sum = 0; int n = 0; uint32_t t0 = millis();
  while (millis() - t0 < AMBIENT_MS) { sum += readAvg(LIGHT_PIN); n++; delay(10); }
  ambient = sum / n;
  sunSmooth = 0;
  Serial.printf("ambient light = %d raw (sun 0 %%), 100 %% at %d raw\n", ambient, LIGHT_MAX_RAW);
  if (ambient >= LIGHT_MAX_RAW) Serial.println("!! room is brighter than LIGHT_MAX_RAW - sun will stay at 0 %. Raise LIGHT_MAX_RAW");
}

int readSun() {
  lightRaw = readAvg(LIGHT_PIN);
  int pct = sunPercent(lightRaw, ambient, LIGHT_MAX_RAW);    // how much brighter than the room (panel_logic)
  sunSmooth = sunSmooth < 0 ? pct : sunSmooth + (pct - sunSmooth) * SUN_SMOOTH;
  return sunOverride >= 0 ? sunOverride : (int)(sunSmooth + 0.5f);
}

int readZone() {
  noInterrupts(); long steps = encSteps; interrupts();
  int z = zoneFromSteps(ENC_REVERSE ? -steps : steps, CLICKS_PER_TURN * STEPS_PER_CLICK);   // wraps every turn
  return zoneOverride >= 0 ? zoneOverride : z;
}

// ================= UMBRELLA MESSAGES =================
// From the umbrella over ESP-NOW (updateLink), or typed by hand. Repeats are harmless: the candle ignores them.
void onUmbrellaMsg(UmbrellaMsg m, uint32_t now) {
  if (m == UMSG_WIND_RETURN) { candleOnReturn(candle, now); Serial.println("got WIND RETURN: candle relighting"); }
  if (m == UMSG_WIND_DONE)   { candleOnDone(candle, now);   Serial.println("got WIND DONE: candle lit, wind off"); }
}

// ================= SEND =================
// Sends on any change (sun only past SUN_SEND_STEP) and on the heartbeat, so a lost packet is fixed within 1 s.
void sendState(const PanelState &s, uint32_t now) {
  bool changed = s.zone != sent.zone || s.wind != sent.wind || abs(s.sun - sent.sun) >= SUN_SEND_STEP;
  if (!changed && now - lastSendMs < HEARTBEAT_MS) return;
  char msg[MSG_MAX_LEN];
  if (!formatPanel(s, msg, sizeof msg)) return;              // out of range: never send a bad message
  lastSendMs = now;
  linkSend(msg);
  if (changed) Serial.printf("TX %s\n", msg);                  // heartbeats are sent silently (p shows them)
  sent = s;
}

// ================= COMMANDS =================
void printStatus() {
  static const char *C[] = {"lit", "OUT", "relighting"};
  Serial.printf("status: sun %d %% (raw %d, ambient %d)%s  zone %d%s  wind %s  candle %s  mic %.0f %%\n",
                sent.sun, lightRaw, ambient, sunOverride >= 0 ? " [override]" : "",
                sent.zone, zoneOverride >= 0 ? " [override]" : "", sent.wind ? "ON" : "off", C[candle.state], windPct);
  micPrintCalibration();
  Serial.printf("link: %lu received, %lu dropped\n", (unsigned long)linkRxCount(), (unsigned long)linkDropCount());
}

void command(String s, uint32_t now) {
  s.trim();
  if (s == "") return;
  UmbrellaMsg m = parseUmbrellaMsg(s.c_str());
  if (m != UMSG_NONE) { onUmbrellaMsg(m, now); return; }
  if (s == "p")                printStatus();
  else if (s == "c")           calibrateAmbient();
  else if (s == "t")           { micRunTest(); blowInit(blow); windPct = 0; Serial.println("back to normal"); }
  else if (s == "s")           { sunOverride = -1; Serial.println("sun: sensor"); }
  else if (s.startsWith("s ")) { sunOverride = constrain(s.substring(2).toInt(), 0L, 100L); Serial.printf("sun override %d %%\n", sunOverride); }
  else if (s == "r")           { zoneOverride = -1; Serial.println("zone: knob"); }
  else if (s.startsWith("r ")) { int z = s.substring(2).toInt(); if (z >= 1 && z <= 8) { zoneOverride = z; Serial.printf("zone override %d\n", z); } }
  else if (s == "w")           fakeBlow = true;
  else if (s == "d")           { dbg = !dbg; Serial.printf("debug %s\n", dbg ? "on" : "off"); }
  else if (s == "m")           micToggleDiag();
  else if (s == "x")           micRawDump();
  else if (s == "l")           { ledTest = (ledTest + 1) % 3; Serial.printf("candle LED test: %s\n", ledTest == 0 ? "normal" : ledTest == 1 ? "forced off" : "forced on"); }
  else Serial.println("p status  c ambient  t mic cal  s 45|s  r 5|r  w blow  WIND RETURN|WIND DONE  d m x l debug");
}

void updateLink(uint32_t now) {
  char buf[MSG_MAX_LEN];
  while (linkReceive(buf, sizeof buf)) {
    UmbrellaMsg m = parseUmbrellaMsg(buf);
    if (m == UMSG_NONE) continue;                            // anything else (other boards' traffic) is ignored
    static UmbrellaMsg last = UMSG_NONE; static uint32_t lastMs = 0;
    if (m == last && now - lastMs < 500) continue;           // the umbrella sends each event 3x: print it once
    last = m; lastMs = now;
    onUmbrellaMsg(m, now);
  }
}

void readSerial(uint32_t now) {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { command(line, now); line = ""; }
    else if (line.length() < 40) line += c;                  // cap the length: a stuck stream can't eat memory
  }
}

// ================= MAIN =================
void setup() {
  Serial.begin(115200);
  delay(1500);                                               // give USB serial time to connect
  pinMode(LED_PIN, OUTPUT);
  analogWrite(LED_PIN, 255);                                 // candle starts lit
  analogReadResolution(12);
  analogSetPinAttenuation(LIGHT_PIN, ADC_11db);
  micBegin();
  pinMode(ENC_A_PIN, INPUT_PULLUP); pinMode(ENC_B_PIN, INPUT_PULLUP);
  encState = (digitalRead(ENC_A_PIN) << 1) | digitalRead(ENC_B_PIN);
  attachInterrupt(digitalPinToInterrupt(ENC_A_PIN), onEnc, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B_PIN), onEnc, CHANGE);
  blowInit(blow);
  candleInit(candle, millis());
  linkBegin();
  Serial.println("\nGizmo control panel - phase 5. Keep the light sensor in normal room light for 1 s...");
  calibrateAmbient();
  Serial.println("knob position now = start of zone 1. Commands: p c t  s 45  r 5  w  WIND RETURN  WIND DONE  d m x l");
  micPrintCalibration();
}

void loop() {
  uint32_t now = millis();
  readSerial(now);
  updateLink(now);

  // wind: one mic window (~50 ms) per loop, smoothed, then the blow detector (held BLOW_PCT for BLOW_MS)
  float lvl = micLevelPct();
  // A window only counts if it's STEADY like blowing; a knock or bump is one spike -> counts as 0
  float eff = blowLevel(lvl, micSteadiness(), MIN_STEADY);
  windPct += (eff - windPct) * MIC_SMOOTH;
  now = millis();                                            // the mic window took ~50 ms
  bool blown = blowUpdate(blow, windPct, now, BLOW_PCT, BLOW_MS) || fakeBlow;
  fakeBlow = false;
  if (blown && candleBlowOut(candle, now)) Serial.println("BLOW: candle out, wind ON");   // ignored unless fully lit

  // candle: timeouts so it never stays dark if the umbrella goes quiet, then the LED brightness
  candleTick(candle, now, OUT_TIMEOUT_MS, RELIGHT_TIMEOUT_MS);
  uint8_t led = ledTest == 1 ? 0 : ledTest == 2 ? 255 : candleBrightness(candle, now, FADE_MS);
  analogWrite(LED_PIN, led);

  PanelState s = { readSun(), readZone(), candleWindOn(candle) };
  sendState(s, now);

  static uint32_t lastDbg = 0;
  if (dbg && now - lastDbg > 250) {
    lastDbg = now;
    noInterrupts(); long steps = encSteps; interrupts();
    Serial.printf("raw  light %4d (ambient %d)  enc steps %ld  mic rms %.0f steady %.2f%s  blow lvl %.0f %%  blow %s\n",
                  lightRaw, ambient, steps, micRms(), micSteadiness(), micSteadiness() < MIN_STEADY ? " (spiky: ignored)" : "",
                  windPct, blow.armed ? "armed" : "wait for quiet");
  }
}
