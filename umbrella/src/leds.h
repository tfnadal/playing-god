// Gizmo umbrella - LEDs: 6 panel strands (20 seeds each) + the base RGB strip (16 LEDs).
// main.cpp decides the weather; this file only draws it.
#pragma once
#include <stdint.h>
#include "umbrella_logic.h"

void ledsBegin();
// Called every loop. Draws and shows one frame every FRAME_MS, otherwise returns straight away (never blocks).
void ledsUpdate(uint32_t now);
// What to show: weather + the levels behind it (sun % sets the sun brightness, zone sets the rain flash rate).
void ledsSetWeather(Weather w, int sunPct, int zone);
// Testing on one panel: show this animation on EVERY connected panel, whatever the weather. -1 = back to normal.
void ledsForce(int anim);
void ledsLightning(uint32_t now);           // start one lightning strike on the base strip
void ledsSetMotorRunning(bool running);     // lowers the current budget while the motor runs (used from phase 3)
void ledsSetMaster(uint8_t level);          // overall brightness 0-255
void ledsColourTest();                      // blocking ~3 s: red, green, blue on every strand
void ledsIdentify();                        // blocking ~4 s: strand n lights n seeds, base lights 7
void ledsPrintStatus();
