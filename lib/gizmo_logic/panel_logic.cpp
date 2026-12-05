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
