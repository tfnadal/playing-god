// Gizmo - control panel logic. See panel_logic.h.
#include "panel_logic.h"

// ---------- sun ----------
int sunPercent(int raw, int ambient, int maxRaw) {
  if (maxRaw <= ambient) return 0;
  if (raw <= ambient) return 0;
  if (raw >= maxRaw) return 100;
  // long maths: (raw - ambient) * 100 fits easily, and integer division rounds down, so 100 % only at maxRaw
  return (int)((long)(raw - ambient) * 100 / (maxRaw - ambient));
}

bool sunActive(int pct, bool wasActive, int onPct, int offPct) {
  return wasActive ? pct >= offPct : pct > onPct;
}

// ---------- rain ----------
int zoneFromSteps(long steps, int stepsPerTurn) {
  if (stepsPerTurn <= 0) return 1;
  long a = steps % stepsPerTurn;           // C++ % keeps the sign of steps (e.g. -1 % 80 = -1)...
  if (a < 0) a += stepsPerTurn;            // ...so shift negatives into 0..stepsPerTurn-1
  return (int)(a * 8 / stepsPerTurn) + 1;  // 0..7 -> zone 1..8
}

// ---------- blow detector ----------
void blowInit(BlowDetector &d) { d.armed = true; d.above = false; d.aboveSince = 0; }

bool blowUpdate(BlowDetector &d, float levelPct, uint32_t now, float thresholdPct, uint32_t holdMs) {
  if (levelPct < thresholdPct) {           // quiet: re-arm and reset the timer
    d.armed = true;
    d.above = false;
    return false;
  }
  if (!d.armed) return false;              // still the same blow that already counted
  if (!d.above) { d.above = true; d.aboveSince = now; }
  if (now - d.aboveSince >= holdMs) {      // held long enough: one blow
    d.armed = false;
    d.above = false;
    return true;
  }
  return false;
}

// ---------- blow vs bump ----------
void highPassInit(HighPass &h, float cutoffHz, float sampleHz) {
  h.prevX = h.prevY = 0;
  if (cutoffHz <= 0 || sampleHz <= 0) { h.a = 1; return; }   // a = 1 with no history = passes x straight through
  float rc = 1.0f / (2.0f * 3.14159265f * cutoffHz), dt = 1.0f / sampleHz;
  h.a = rc / (rc + dt);
}

float highPassStep(HighPass &h, float x) {
  // first-order high-pass: y[n] = a * (y[n-1] + x[n] - x[n-1])
  float y = h.a * (h.prevY + x - h.prevX);
  h.prevX = x; h.prevY = y;
  return y;
}

float steadiness(const float *subRms, int n) {
  if (!subRms || n <= 0) return 1;
  float lo = subRms[0], hi = subRms[0];
  for (int i = 1; i < n; i++) { if (subRms[i] < lo) lo = subRms[i]; if (subRms[i] > hi) hi = subRms[i]; }
  if (hi <= 0) return 1;                     // silence
  return lo / hi;
}

float blowLevel(float levelPct, float steady, float minSteady) { return steady >= minSteady ? levelPct : 0; }

float sustainedPeak(const float *slots, int n, int span) {
  if (!slots || n <= 0 || span <= 0) return 0;
  if (span > n) span = n;
  float best = 0; bool first = true;
  for (int i = 0; i + span <= n; i++) {      // every window of `span` slots: its quietest slot
    float m = slots[i];
    for (int j = 1; j < span; j++) if (slots[i + j] < m) m = slots[i + j];
    if (first || m > best) { best = m; first = false; }
  }
  return best;
}

// ---------- candle ----------
static void candleSet(Candle &c, CandleState s, uint32_t now) { c.state = s; c.since = now; }

void candleInit(Candle &c, uint32_t now) { candleSet(c, CANDLE_LIT, now); }

bool candleBlowOut(Candle &c, uint32_t now) {
  if (c.state != CANDLE_LIT) return false;   // already out or relighting: blowing does nothing
  candleSet(c, CANDLE_OUT, now);
  return true;
}

void candleOnReturn(Candle &c, uint32_t now) {
  if (c.state == CANDLE_OUT) candleSet(c, CANDLE_RELIGHTING, now);
}

void candleOnDone(Candle &c, uint32_t now) {
  if (c.state != CANDLE_LIT) candleSet(c, CANDLE_LIT, now);
}

void candleTick(Candle &c, uint32_t now, uint32_t outTimeoutMs, uint32_t relightTimeoutMs) {
  if (c.state == CANDLE_OUT && now - c.since > outTimeoutMs)              candleSet(c, CANDLE_RELIGHTING, now);
  else if (c.state == CANDLE_RELIGHTING && now - c.since > relightTimeoutMs) candleSet(c, CANDLE_LIT, now);
}

bool candleWindOn(const Candle &c) { return c.state != CANDLE_LIT; }

uint8_t candleBrightness(const Candle &c, uint32_t now, uint32_t fadeMs) {
  if (c.state == CANDLE_LIT) return 255;
  if (c.state == CANDLE_OUT) return 0;
  if (fadeMs == 0) return 255;
  float t = (float)(now - c.since) / (float)fadeMs;
  if (t >= 1.0f) return 255;
  return (uint8_t)(t * t * 255.0f + 0.5f);
}
