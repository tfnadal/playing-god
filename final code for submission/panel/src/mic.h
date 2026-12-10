// Gizmo panel - MAX4466 mic on D0: blow level as 0-100 %.
// 0 % = the quiet room, 100 % = the loudest blow HELD for 0.5 s during the "t" calibration (saved in flash).
// Measured on the high-passed signal, so bump thumps and settling drift don't count.
// Taken unchanged from hardware-tests/control-panel, where it was tuned.
#pragma once
#include <stdint.h>

void  micBegin();                 // ADC setup + loads the saved calibration
float micLevelPct();              // samples one MIC_WINDOW_MS window (blocks ~50 ms) -> level 0-100 %
void  micRunTest();               // "t": 3 s quiet + 30 s recording, prints a graph, saves the calibration (~35 s, blocks)
void  micToggleDiag();            // "m": one CSV line per window
void  micRawDump();               // "x": 4096 back-to-back samples
float micRms();                   // last window's filtered RMS (for the debug line)
float micSteadiness();            // last window's steadiness 0-1: blowing ~0.5-1, a knock ~0-0.2
void  micPrintCalibration();
