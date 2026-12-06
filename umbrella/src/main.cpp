// Gizmo - UMBRELLA board (SparkFun ESP32-S3 Thing Plus).
// Phase 5: LEDs + motor, driven by the control panel over ESP-NOW ("P sun=.. zone=.. wind=..").
// Typing a weather command (s, r, b, 0) switches to LOCAL mode and ignores the panel until you type "panel".
//
// Serial commands (type + Enter):
//   WEATHER  s          sun on/off (at SUN_TEST_PCT)     s 45   sun at 45 %
//            r 3        rain zone 1-8 (1 = off)         b      rainbow (sun + rain together)
//            w          WIND: lightning + flip inside-out, hold, back to open (needs homing)
//            light      lightning only                   0      everything off (idle)
//   MOTOR    hold UP / DOWN arrow   jog (no limits - this is how you find them)
//            h  this is FOLDED (sets 0)   o  this is OPEN (saved)   u  this is INSIDE-OUT (saved)
//            go f / go o / go u     go to folded / open / inside-out
//            g 15       go to about 15 mm down from folded            x  stop
//   First time: jog to folded, h; jog to open, o; jog to inside-out, u. After that only h when the position is lost.
//   LEDS     show sun | show rain | show rainbow | show off | show auto
//            t  colour test on/off (all strands cycle R, G, B)    i  identify on/off (panel n = n green seeds)
//            m 0-255    master brightness
//   LINK     panel      listen to the panel again (after a local weather command)
//   SOUND    thunder    send WIND to the Bela only (every Bela line is echoed on USB as "BELA ...")
//   p status    ? this list

#include <Arduino.h>
#include "leds.h"
#include "motor.h"
#include "umbrella_logic.h"
#include "panel_logic.h"     // sunActive()
#include "protocol.h"
#include "gizmo_link.h"
#include "sound.h"

// ---------- settings ----------
const int      SUN_TEST_PCT  = 80;            // "s" with no number
const int      SUN_ON_PCT    = 20;            // sun counts as "active" above this (sun mode, rainbow)...
const int      SUN_OFF_PCT   = 15;            // ...and stops below this. The gap stops flicker near the line
const uint32_t WIND_HOLD_MS  = 1000;          // time held inside-out
const bool     AUTO_FOLD     = true;          // fold closed after IDLE_FOLD_MS of idle, open again on the next input
const uint32_t IDLE_FOLD_MS  = 10UL * 60 * 1000;   // 10 minutes
const float    FOLDED_BELOW  = 5.0;           // s under this (mm) counts as "folded" when deciding to reopen
const bool     USE_LINK      = false;          // false = Wi-Fi / ESP-NOW off (motor test: same conditions as motor-jog-100)
const uint32_t LINK_TIMEOUT_MS = 3000;        // no panel message this long (3 missed heartbeats) = panel lost -> idle

// ---------- inputs (from the panel, or typed by hand in LOCAL mode) ----------
int  sunPct = 0;
int  zone   = 1;
bool sunOn  = false;

// link
bool     usePanel   = true;                   // false after a local weather command, until "panel"
bool     panelOk    = false;                  // heard from the panel recently
uint32_t lastPanelMs = 0;
bool     lastWind   = false;                  // for the wind 0 -> 1 edge

// One-off events go to the panel a few times (broadcast has no acks); the panel ignores repeats.
void tellPanel(const char *msg) { linkSendRepeat(msg); Serial.printf("TX %s\n", msg); }

Weather  weather = WEATHER_IDLE;
WindSeq  wind;
bool     windRecovering = false;              // a motor error happened in this wind; now heading back to open
uint32_t lastActive = 0;                      // last time anything was happening (for the idle fold)
bool     foldedForIdle = false;               // we folded because of idle -> reopen on the next input

void applyWeather() {
  sunOn = sunActive(sunPct, sunOn, SUN_ON_PCT, SUN_OFF_PCT);
  weather = weatherMode(sunOn, zone);
  ledsSetWeather(weather, sunPct, zone);
}

void startWind(uint32_t now) {
  ledsLightning(now);                         // lightning and thunder always play...
  soundWind();
  if (!motorHomed()) {                         // can't move: say DONE straight away so the candle relights
    Serial.println("wind: lightning only - motor position unknown (jog to folded, h)");
    tellPanel(MSG_WIND_DONE);
    return;
  }
  if (wind.step != WIND_IDLE) { Serial.println("wind: already running - ignored"); return; }
  windSeqUpdate(wind, true, false, now, WIND_HOLD_MS);   // IDLE -> UP (returns WEV_START)
  windRecovering = false;
  Serial.println("WIND START");
  motorGoTo(POS_INSIDE, now);
}

// The wind sequence: runs every loop. Movement targets come from the step it's in.
void updateWind(uint32_t now) {
  if (wind.step == WIND_IDLE) return;
  if (motorError()) {
    // Never leave the canopy inside-out: after the first motor error, try ONCE to go back to open, gently
    // (60 % all the way). Only if that fails too, give up - the candle still has to relight.
    if (!windRecovering) {
      windRecovering = true;
      Serial.println("wind: motor error - returning to open gently");
      wind.step = WIND_BACK;
      tellPanel(MSG_WIND_RETURN);
      motorGoTo(POS_OPEN, now, true);
      return;
    }
    windSeqAbort(wind);
    windRecovering = false;
    Serial.println("wind aborted - motor error twice. Jog it with the arrows and check the log above");
    tellPanel(MSG_WIND_DONE);                 // the candle must still relight
    return;
  }
  WindEvent e = windSeqUpdate(wind, false, motorAtTarget(), now, WIND_HOLD_MS);
  if (e == WEV_RETURN) { tellPanel(MSG_WIND_RETURN); motorGoTo(POS_OPEN, now); }   // candle starts relighting
  if (e == WEV_DONE)   { tellPanel(MSG_WIND_DONE); windRecovering = false; }           // candle fully lit
}

// Fold away after a long idle, open again when something happens. Only once homed, and never mid-move or mid-wind.
void updateIdleFold(uint32_t now) {
  bool active = weather != WEATHER_IDLE || wind.step != WIND_IDLE;
  if (active) lastActive = now;
  if (!AUTO_FOLD || !motorHomed() || motorBusy() || wind.step != WIND_IDLE) return;
  if (!active && !foldedForIdle && now - lastActive > IDLE_FOLD_MS) {
    Serial.println("idle: folding closed");
    if (motorGoTo(POS_FOLDED, now)) foldedForIdle = true;
  }
  if (active && foldedForIdle && motorPos() < FOLDED_BELOW) {
    Serial.println("input: opening");
    if (motorGoTo(POS_OPEN, now)) foldedForIdle = false;
  }
}

// ================= LINK =================
// Everything from the panel arrives here. Only well-formed panel messages are used (protocol.h is strict).
void updateLink(uint32_t now) {
  char buf[MSG_MAX_LEN];
  while (linkReceive(buf, sizeof buf)) {
    PanelState st;
    if (!parsePanel(buf, &st)) {              // someone else's ESP-NOW traffic, or garbled: ignore
      Serial.printf("RX ignored: %s\n", buf);
      continue;
    }
    Serial.printf("RX %s%s\n", buf, usePanel ? "" : "  (LOCAL mode - not used)");   // every panel message, heartbeats too
    lastPanelMs = now;
    if (!panelOk) { panelOk = true; Serial.println("link: panel connected"); }
    if (!usePanel) continue;
    if (st.sun != sunPct || st.zone != zone) { sunPct = st.sun; zone = st.zone; applyWeather(); }
    if (risingEdge(st.wind, lastWind)) startWind(now);   // only the change 0 -> 1, never a repeated heartbeat
  }
  // Panel gone quiet: go idle (LEDs off), so the umbrella never sits showing old weather forever.
  if (panelOk && linkLost(now, lastPanelMs, LINK_TIMEOUT_MS)) {
    panelOk = false;
    lastWind = false;                         // so its first wind=1 after coming back counts as a new blow
    Serial.println("link: panel LOST - going idle");
    if (usePanel) { sunPct = 0; zone = 1; applyWeather(); }
  }
}

void setLocal() {                             // a weather command typed by hand: stop listening to the panel
  if (usePanel) Serial.println("LOCAL mode: panel ignored until you type panel");
  usePanel = false;
}

void help() {
  Serial.println("weather: s | s 45   r 3   b   w (wind)   light   0");
  Serial.println("motor:   hold UP/DOWN arrow to jog   h = folded here   o = open here   u = inside-out here");
  Serial.println("         go f | go o | go u   g 15 (mm)   x stop");
  Serial.println("leds:    show sun|rain|rainbow|off|auto   t colour test on/off   i identify on/off   m 0-255   p status");
  Serial.println("link:    panel (listen to the panel again after a local weather command)   sound: thunder");
}

void command(String s) {
  s.trim();
  if (s == "") return;
  uint32_t now = millis();
  if (s == "s")                 { setLocal(); sunPct = sunPct ? 0 : SUN_TEST_PCT; applyWeather(); }
  else if (s.startsWith("s "))  { setLocal(); sunPct = constrain(s.substring(2).toInt(), 0L, 100L); applyWeather(); }
  else if (s.startsWith("r"))   { int z = s.substring(1).toInt(); if (z >= 1 && z <= 8) { setLocal(); zone = z; applyWeather(); } else Serial.println("rain zone is 1-8, e.g. r 3"); }
  else if (s == "b")            { setLocal(); sunPct = SUN_TEST_PCT; zone = 5; applyWeather(); }
  else if (s == "0")            { setLocal(); sunPct = 0; zone = 1; applyWeather(); }
  else if (s == "panel")        { usePanel = true; Serial.println("listening to the panel"); }
  else if (s == "w")            startWind(now);
  else if (s == "light")        ledsLightning(now);
  else if (s == "thunder")      soundWind();
  else if (s == "h")            motorSetHere(POS_FOLDED);
  else if (s == "o")            motorSetHere(POS_OPEN);
  else if (s == "u")            motorSetHere(POS_INSIDE);
  else if (s == "go f")         { foldedForIdle = false; motorGoTo(POS_FOLDED, now); }   // manual fold: stays folded
  else if (s == "go o")         { foldedForIdle = false; motorGoTo(POS_OPEN, now); }
  else if (s == "go u")         motorGoTo(POS_INSIDE, now);
  else if (s.startsWith("g "))  motorGoToMm(s.substring(2).toFloat(), now);
  else if (s == "x")            { if (wind.step != WIND_IDLE) { windSeqAbort(wind); Serial.println("WIND DONE (stopped)"); } motorStop("x"); }
  else if (s == "show sun")     { ledsTest(TEST_OFF); ledsForce(ANIM_SUN); }
  else if (s == "show rain")    { ledsTest(TEST_OFF); ledsForce(ANIM_RAIN); }
  else if (s == "show rainbow") { ledsTest(TEST_OFF); ledsForce(ANIM_RAINBOW); }
  else if (s == "show off")     { ledsTest(TEST_OFF); ledsForce(ANIM_OFF); }
  else if (s == "show auto")    { ledsTest(TEST_OFF); ledsForce(-1); }
  else if (s == "t")            ledsTest(ledsTestMode() == TEST_COLOUR ? TEST_OFF : TEST_COLOUR);     // t again = off
  else if (s == "i")            ledsTest(ledsTestMode() == TEST_IDENTIFY ? TEST_OFF : TEST_IDENTIFY); // i again = off
  else if (s.startsWith("m "))  ledsSetMaster(constrain(s.substring(2).toInt(), 0L, 255L));
  else if (s == "p")            {}
  else { help(); return; }
  ledsPrintStatus();                          // every command shows the result
  motorPrintStatus();
  soundPrintStatus();
  Serial.printf("link: %s, %s, %lu received, %lu dropped\n", usePanel ? "PANEL mode" : "LOCAL mode",
                panelOk ? "panel connected" : "no panel", (unsigned long)linkRxCount(), (unsigned long)linkDropCount());
}

// Arrow keys: a terminal sends ESC [ A (up) / ESC [ B (down) straight away and repeats them while held
// (first repeat after ~500 ms, then every ~30-50 ms). So "held" = a key arrived recently; the longer first
// timeout covers the gap before auto-repeat starts. Same scheme as hardware-tests/motor-and-leds.
int keyDir = 0; uint32_t lastKeyMs = 0; bool repeating = false;
bool keyHeld() { return keyDir && millis() - lastKeyMs < (repeating ? 150 : 650); }
void onArrow(int d) {
  uint32_t now = millis();
  if (wind.step != WIND_IDLE) { windSeqAbort(wind); Serial.println("WIND DONE (stopped)"); }
  if (d == keyDir && now - lastKeyMs < 650) repeating = true;
  else { repeating = false; motorJog(d, now); }
  keyDir = d; lastKeyMs = now;
}

// Characters arrive one at a time (no send-on-enter), so this echoes them and handles backspace itself.
void readSerial() {
  static int esc = 0; static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (esc == 0 && c == 27) esc = 1;
    else if (esc == 1 && c == '[') esc = 2;
    else if (esc == 2) { esc = 0; if (c == 'A') onArrow(-1); if (c == 'B') onArrow(+1); }
    else {
      esc = 0;
      if (c == '\n' || c == '\r') { if (line.length()) Serial.println(); command(line); line = ""; }
      else if (c == 8 || c == 127) { if (line.length()) { line.remove(line.length() - 1); Serial.print("\b \b"); } }
      else if (line.length() < 40) { line += c; Serial.print(c); }   // cap the length: a stuck stream can't eat memory
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);                                // give USB serial time to connect
  randomSeed(esp_random());                   // different rain pattern every boot
  ledsBegin();
  motorBegin();
  windSeqInit(wind);
  if (USE_LINK) linkBegin();
  else Serial.println("link: Wi-Fi OFF (USE_LINK = false) - panel ignored, use typed commands");
  soundBegin();
  applyWeather();
  Serial.println("\nGizmo umbrella - phase 5 (LEDs + motor + panel link). Everything starts OFF (idle).");
  help();
}

void loop() {
  uint32_t now = millis();
  readSerial();
  updateLink(now);
  if (keyDir && !keyHeld()) { keyDir = 0; motorStop("arrow released"); }   // jog ends when the key is let go
  motorUpdate(now);
  updateWind(now);
  updateIdleFold(now);
  ledsSetMotorRunning(motorBusy());           // LEDs drop to the lower current budget while the motor runs
  ledsUpdate(now);
  soundUpdate(weather, sunOn, sunPct, zone, now);           // Bela follows the same weather as the LEDs

  static uint32_t lastPrint = 0;              // position every 250 ms while moving
  if (motorBusy() && now - lastPrint > 250) { lastPrint = now; motorPrintStatus(); }
}
