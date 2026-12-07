// Gizmo - control panel logic (XIAO ESP32-S3). Pure functions: no pins, no millis() - the caller passes the time in,
// so everything here can be tested on a PC.
//
// Times are uint32_t milliseconds from millis(). Differences are always worked out as (now - then), which stays
// correct when millis() wraps round after ~49 days.

#pragma once
#include <stdint.h>

// ---------- sun ----------
// How much brighter than the room it is. 0 % at or below the ambient reading (taken at boot or with "c"),
// 100 % at maxRaw (the brightest the sensor reads, 4095 for the 12-bit ADC). If maxRaw <= ambient (room already
// at full scale) it returns 0, because there's no range left to be brighter in.
int sunPercent(int raw, int ambient, int maxRaw);

// Sun "active" with hysteresis: turns on above onPct, only turns off again below offPct. Stops the rainbow
// flickering on and off when a torch hovers right at the threshold. Use offPct < onPct.
bool sunActive(int pct, bool wasActive, int onPct, int offPct);

// ---------- rain ----------
// Knob angle within one turn -> zone 1-8 (45 degrees each), measured from the power-up position.
// Wraps both ways: turning on past zone 8 gives 1, turning backwards past 1 gives 8, for any number of turns.
// stepsPerTurn = encoder steps in 360 degrees (e.g. 20 clicks x 4). If it's <= 0 (bad setting) returns zone 1 (off).
int zoneFromSteps(long steps, int stepsPerTurn);

// ---------- wind: blow detector ----------
// A blow counts when the mic level stays at or above thresholdPct for holdMs. After counting once, the level has to
// drop below the threshold before another blow can count (so one long blow = one event).
struct BlowDetector {
  bool     armed;       // false after a blow counted, until the level drops again
  bool     above;       // currently at/above the threshold (and armed)
  uint32_t aboveSince;  // when "above" started
};
void blowInit(BlowDetector &d);
bool blowUpdate(BlowDetector &d, float levelPct, uint32_t now, float thresholdPct, uint32_t holdMs);   // true once per blow

// ---------- wind: telling a blow from a bump ----------
// Blowing is steady broadband noise; a bump is a short low thump plus the mic module settling afterwards.
// 1) High-pass filter the mic samples (~150 Hz): removes the thump and the slow drift, keeps the rush of breath.
struct HighPass { float a, prevX, prevY; };
void  highPassInit(HighPass &h, float cutoffHz, float sampleHz);   // cutoff <= 0 or sampleHz <= 0: passes through
float highPassStep(HighPass &h, float x);                          // one sample in, one filtered sample out
// 2) Steadiness of one window: its quietest sub-block RMS / its loudest (0-1). Blowing ~0.5-1, a knock ~0-0.2.
//    All-zero (silence) or n <= 0 gives 1 (nothing unsteady about silence).
float steadiness(const float *subRms, int n);
// 3) Only steady windows count as blowing: the level if steadiness >= minSteady, else 0.
float blowLevel(float levelPct, float steady, float minSteady);
// Calibration: loudest SUSTAINED level = the max over time of the min of `span` consecutive slots (e.g. 5 x 100 ms
// = a 0.5 s hold), so one spike (a bump during calibration) can't set 100 %. n < span uses the whole array.
// n <= 0 or span <= 0 gives 0.
float sustainedPeak(const float *slots, int n, int span);

// ---------- wind: candle LED ----------
// LIT --blow--> OUT --"WIND RETURN"--> RELIGHTING --"WIND DONE"--> LIT
// The ribs' movement drives the relight. Timeouts make sure it never stays dark if the umbrella goes quiet:
//   OUT for longer than outTimeoutMs        -> starts relighting by itself
//   RELIGHTING longer than relightTimeoutMs -> LIT
// Messages in the wrong state are ignored (a late or repeated RETURN/DONE does nothing), except DONE while OUT,
// which means RETURN got lost: go straight to LIT.
enum CandleState { CANDLE_LIT, CANDLE_OUT, CANDLE_RELIGHTING };
struct Candle {
  CandleState state;
  uint32_t    since;    // when the current state started
};
void candleInit(Candle &c, uint32_t now);
bool candleBlowOut(Candle &c, uint32_t now);    // only works when LIT; returns true if it went out
void candleOnReturn(Candle &c, uint32_t now);
void candleOnDone(Candle &c, uint32_t now);
void candleTick(Candle &c, uint32_t now, uint32_t outTimeoutMs, uint32_t relightTimeoutMs);
bool candleWindOn(const Candle &c);             // the "wind" field sent to the umbrella: true unless fully LIT
// LED brightness 0-255: LIT 255, OUT 0, RELIGHTING ramps up over fadeMs, squared so it looks even to the eye,
// then stays at 255 until DONE. fadeMs = 0 means jump straight to 255.
uint8_t candleBrightness(const Candle &c, uint32_t now, uint32_t fadeMs);
