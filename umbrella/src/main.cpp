// Gizmo - UMBRELLA board (SparkFun ESP32-S3 Thing Plus).
// Phase 3: LEDs + motor. The weather is set by hand over serial; phase 5 replaces that with the panel's messages.
//
// Serial commands (type + Enter):
//   WEATHER  s          sun on/off (at SUN_TEST_PCT)     s 45   sun at 45 %
//            r 3        rain zone 1-8 (1 = off)         b      rainbow (sun + rain together)
//            w          WIND: lightning + flip inside-out, hold, back to open (needs homing)
//            light      lightning only                   0      everything off (idle)
//   MOTOR    h          home (finds folded, then backs off)          o  open (ribs flat)
//            u          inside-out                                   f  fold closed
//            g 15       go to s = 15 mm (0 folded, 22.28 open, 34.24 inside-out)
//            j 2 / j -2 jog 2 mm down / up, slow, no limits (works before homing)      x  stop
//   LEDS     show sun | show rain | show rainbow | show off | show auto     t colour test   i identify
//            m 0-255    master brightness
//   p status    ? this list

#include <Arduino.h>
#include "leds.h"
#include "motor.h"
#include "umbrella_logic.h"
#include "panel_logic.h"     // sunActive()

// ---------- settings ----------
const int      SUN_TEST_PCT  = 80;            // "s" with no number
const int      SUN_ON_PCT    = 20;            // sun counts as "active" above this (sun mode, rainbow)...
const int      SUN_OFF_PCT   = 15;            // ...and stops below this. The gap stops flicker near the line
const uint32_t WIND_HOLD_MS  = 1000;          // time held inside-out
const bool     HOME_ON_BOOT  = false;         // true once the mechanism is trusted: homes by itself at power-up
const bool     AUTO_FOLD     = true;          // fold closed after IDLE_FOLD_MS of idle, open again on the next input
const uint32_t IDLE_FOLD_MS  = 10UL * 60 * 1000;   // 10 minutes
const float    FOLDED_BELOW  = 5.0;           // s under this (mm) counts as "folded" when deciding to reopen

// ---------- inputs (set by hand for now, from the panel in phase 5) ----------
int  sunPct = 0;
int  zone   = 1;
bool sunOn  = false;

Weather  weather = WEATHER_IDLE;
WindSeq  wind;
uint32_t lastActive = 0;                      // last time anything was happening (for the idle fold)
bool     foldedForIdle = false;               // we folded because of idle -> reopen on the next input

void applyWeather() {
  sunOn = sunActive(sunPct, sunOn, SUN_ON_PCT, SUN_OFF_PCT);
  weather = weatherMode(sunOn, zone);
  ledsSetWeather(weather, sunPct, zone);
}

void startWind(uint32_t now) {
  ledsLightning(now);                         // lightning always plays...
  if (!motorHomed()) { Serial.println("wind: lightning only - motor not homed (h)"); return; }
  if (wind.step != WIND_IDLE) { Serial.println("wind: already running - ignored"); return; }
  windSeqUpdate(wind, true, false, now, WIND_HOLD_MS);   // IDLE -> UP (returns WEV_START)
  Serial.println("WIND START");
  motorGoTo(S_INSIDE_OUT, now);               // clamped to the soft limit inside the end stop
}

// The wind sequence: runs every loop. Movement targets come from the step it's in.
void updateWind(uint32_t now) {
  if (wind.step == WIND_IDLE) return;
  if (motorError()) {                         // stall / fault mid-sequence: give up (candle must still relight)
    windSeqAbort(wind);
    Serial.println("WIND DONE (aborted - motor error)");   // phase 5: also sent to the panel
    return;
  }
  WindEvent e = windSeqUpdate(wind, false, motorAtTarget(), now, WIND_HOLD_MS);
  if (e == WEV_RETURN) { Serial.println("WIND RETURN"); motorGoTo(S_OPEN, now); }   // phase 5: sent to the panel
  if (e == WEV_DONE)   Serial.println("WIND DONE");
}

// Fold away after a long idle, open again when something happens. Only once homed, and never mid-move or mid-wind.
void updateIdleFold(uint32_t now) {
  bool active = weather != WEATHER_IDLE || wind.step != WIND_IDLE;
  if (active) lastActive = now;
  if (!AUTO_FOLD || !motorHomed() || motorBusy() || wind.step != WIND_IDLE) return;
  if (!active && !foldedForIdle && now - lastActive > IDLE_FOLD_MS) {
    Serial.println("idle: folding closed");
    if (motorGoTo(S_FOLDED, now)) foldedForIdle = true;
  }
  if (active && foldedForIdle && motorPos() < FOLDED_BELOW) {
    Serial.println("input: opening");
    if (motorGoTo(S_OPEN, now)) foldedForIdle = false;
  }
}

void help() {
  Serial.println("weather: s | s 45   r 3   b   w (wind)   light   0");
  Serial.println("motor:   h home   o open   u inside-out   f fold   g 15 (mm)   j 2 / j -2 jog   x stop");
  Serial.println("leds:    show sun|rain|rainbow|off|auto   t colours   i identify   m 0-255     p status");
}

void command(String s) {
  s.trim();
  if (s == "") return;
  uint32_t now = millis();
  if (s == "s")                 { sunPct = sunPct ? 0 : SUN_TEST_PCT; applyWeather(); }
  else if (s.startsWith("s "))  { sunPct = constrain(s.substring(2).toInt(), 0L, 100L); applyWeather(); }
  else if (s.startsWith("r"))   { int z = s.substring(1).toInt(); if (z >= 1 && z <= 8) { zone = z; applyWeather(); } else Serial.println("rain zone is 1-8, e.g. r 3"); }
  else if (s == "b")            { sunPct = SUN_TEST_PCT; zone = 5; applyWeather(); }
  else if (s == "0")            { sunPct = 0; zone = 1; applyWeather(); }
  else if (s == "w")            startWind(now);
  else if (s == "light")        ledsLightning(now);
  else if (s == "h")            motorHome(now);
  else if (s == "o")            { foldedForIdle = false; motorGoTo(S_OPEN, now); }
  else if (s == "u")            motorGoTo(S_INSIDE_OUT, now);
  else if (s == "f")            { foldedForIdle = false; motorGoTo(S_FOLDED, now); }   // manual fold: stays folded
  else if (s.startsWith("g "))  motorGoTo(s.substring(2).toFloat(), now);
  else if (s.startsWith("j "))  motorJog(s.substring(2).toFloat(), now);
  else if (s == "x")            { if (wind.step != WIND_IDLE) { windSeqAbort(wind); Serial.println("WIND DONE (stopped)"); } motorStop("x"); }
  else if (s == "show sun")     ledsForce(ANIM_SUN);
  else if (s == "show rain")    ledsForce(ANIM_RAIN);
  else if (s == "show rainbow") ledsForce(ANIM_RAINBOW);
  else if (s == "show off")     ledsForce(ANIM_OFF);
  else if (s == "show auto")    ledsForce(-1);
  else if (s == "t")            { if (motorBusy()) motorStop("colour test"); ledsColourTest(); }   // tests block: stop first
  else if (s == "i")            { if (motorBusy()) motorStop("identify"); ledsIdentify(); }
  else if (s.startsWith("m "))  ledsSetMaster(constrain(s.substring(2).toInt(), 0L, 255L));
  else if (s == "p")            {}
  else { help(); return; }
  ledsPrintStatus();                          // every command shows the result
  motorPrintStatus();
}

void readSerial() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { command(line); line = ""; }
    else if (line.length() < 40) line += c;   // cap the length: a stuck stream can't eat memory
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);                                // give USB serial time to connect
  randomSeed(esp_random());                   // different rain pattern every boot
  ledsBegin();
  motorBegin();
  windSeqInit(wind);
  applyWeather();
  Serial.println("\nGizmo umbrella - phase 3 (LEDs + motor). Everything starts OFF (idle).");
  help();
  if (HOME_ON_BOOT) motorHome(millis());
  else Serial.println("motor NOT homed - send h when the canopy is clear");
}

void loop() {
  uint32_t now = millis();
  readSerial();
  motorUpdate(now);
  updateWind(now);
  updateIdleFold(now);
  ledsSetMotorRunning(motorBusy());           // LEDs drop to the lower current budget while the motor runs
  ledsUpdate(now);

  static uint32_t lastPrint = 0;              // position every 250 ms while moving
  if (motorBusy() && now - lastPrint > 250) { lastPrint = now; motorPrintStatus(); }
}
