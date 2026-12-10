// Gizmo umbrella - sound commands to the Bela over UART (GPIO43 TX -> Bela P2.20, GPIO44 RX <- P1.20, 115200).
// One plain-text line per change: "SUN 45", "RAIN 3", "WIND", "STOP" (formats in lib/gizmo_logic/protocol.h).
// Every line sent is also printed on USB as "BELA ...".
#pragma once
#include <stdint.h>
#include "umbrella_logic.h"

void soundBegin();
// Call every loop with the current weather. Sends only what changed:
//   idle            -> "STOP" once (silence)
//   sun active      -> "SUN <sun %>", otherwise "SUN 0"
//   rain            -> "RAIN <zone>" (zone 1 = rain off)
// Coming out of idle sends both SUN and RAIN again, since STOP silenced everything.
void soundUpdate(Weather w, bool sunOn, int sunPct, int zone, uint32_t now);
void soundWind();                 // "WIND": thunder one-shot, layered over whatever is playing
void soundPrintStatus();
