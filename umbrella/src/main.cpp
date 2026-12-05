// Gizmo - UMBRELLA board (SparkFun ESP32-S3 Thing Plus).
// Phase 2: LEDs only. The weather is set by hand over serial; phase 5 replaces that with the panel's messages.
//
// Serial commands (type + Enter):
//   s          sun on/off (at SUN_TEST_PCT)      s 45     sun at 45 %
//   r 3        rain zone 1-8 (1 = off)          b        rainbow (sun + rain together)
//   w          lightning on the base strip      0        everything off (idle)
//   show sun | show rain | show rainbow | show off   -> that animation on EVERY connected panel (for building
//              animations with one panel)      show auto  -> back to normal
//   t          colour test (red, green, blue)   i        identify strands
//   m 0-255    master brightness                p        status
//   ?          this list

#include <Arduino.h>
#include "leds.h"
#include "umbrella_logic.h"
#include "panel_logic.h"     // sunActive()

// ---------- settings ----------
const int SUN_TEST_PCT = 80;   // "s" with no number
const int SUN_ON_PCT   = 20;   // sun counts as "active" above this (sun mode, rainbow)...
const int SUN_OFF_PCT  = 15;   // ...and stops below this. The gap stops flicker when the light sits near the line

// ---------- inputs (set by hand for now, from the panel in phase 5) ----------
int  sunPct = 0;
int  zone   = 1;
bool sunOn  = false;

// Work out the weather from the inputs and pass it to the LEDs. Called whenever an input changes.
void applyWeather() {
  sunOn = sunActive(sunPct, sunOn, SUN_ON_PCT, SUN_OFF_PCT);
  ledsSetWeather(weatherMode(sunOn, zone), sunPct, zone);
}

void help() {
  Serial.println("s | s 45 sun   r 3 rain zone   b rainbow   w lightning   0 all off");
  Serial.println("show sun|rain|rainbow|off|auto   t colour test   i identify   m 0-255 brightness   p status");
}

void command(String s) {
  s.trim();
  if (s == "") return;
  if (s == "s")              { sunPct = sunPct ? 0 : SUN_TEST_PCT; applyWeather(); }
  else if (s.startsWith("s "))  { sunPct = constrain(s.substring(2).toInt(), 0L, 100L); applyWeather(); }
  else if (s.startsWith("r"))   { int z = s.substring(1).toInt(); if (z >= 1 && z <= 8) { zone = z; applyWeather(); } else Serial.println("rain zone is 1-8, e.g. r 3"); }
  else if (s == "b")         { sunPct = SUN_TEST_PCT; zone = 5; applyWeather(); }
  else if (s == "0")         { sunPct = 0; zone = 1; applyWeather(); }
  else if (s == "w")         { ledsLightning(millis()); Serial.println("lightning"); }
  else if (s == "show sun")     ledsForce(ANIM_SUN);
  else if (s == "show rain")    ledsForce(ANIM_RAIN);
  else if (s == "show rainbow") ledsForce(ANIM_RAINBOW);
  else if (s == "show off")     ledsForce(ANIM_OFF);
  else if (s == "show auto")    ledsForce(-1);
  else if (s == "t")         ledsColourTest();
  else if (s == "i")         ledsIdentify();
  else if (s.startsWith("m "))  ledsSetMaster(constrain(s.substring(2).toInt(), 0L, 255L));
  else if (s == "p")         {}                               // status printed below
  else { help(); return; }
  ledsPrintStatus();                                          // every command shows the result
}

void readSerial() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { command(line); line = ""; }
    else if (line.length() < 40) line += c;                   // cap the length: a stuck stream can't eat memory
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);                                                // give USB serial time to connect
  randomSeed(esp_random());                                   // different rain pattern every boot
  ledsBegin();
  applyWeather();
  Serial.println("\nGizmo umbrella - phase 2 (LEDs). Everything starts OFF (idle).");
  help();
}

void loop() {
  readSerial();
  ledsUpdate(millis());
}
