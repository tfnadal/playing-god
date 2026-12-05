// Gizmo - umbrella logic. See umbrella_logic.h.
#include "umbrella_logic.h"
#include <math.h>

// ================= weather =================
Weather weatherMode(bool sunOn, int zone) {
  bool rainOn = zone >= 2 && zone <= 8;
  if (sunOn && rainOn) return WEATHER_RAINBOW;
  if (sunOn)           return WEATHER_SUN;
  if (rainOn)          return WEATHER_RAIN;
  return WEATHER_IDLE;
}

Anim panelAnim(Weather w, int panel) {
  if (panel < 0 || panel > 5) return ANIM_OFF;
  switch (w) {
    case WEATHER_SUN:     return ANIM_SUN;
    case WEATHER_RAIN:    return ANIM_RAIN;
    case WEATHER_RAINBOW:                                   // rainbow on 2 and 5 (opposite), sun 1+6, rain 3+4
      if (panel == 1 || panel == 4) return ANIM_RAINBOW;
      if (panel == 0 || panel == 5) return ANIM_SUN;
      return ANIM_RAIN;
    default:              return ANIM_OFF;
  }
}

float rainFlashRate(int zone) {
  static const float RATE[9] = {0, 0, 0.5f, 1.0f, 1.5f, 2.0f, 1.5f, 1.0f, 0.5f};   // index = zone; [0] unused
  if (zone < 1 || zone > 8) return 0;
  return RATE[zone];
}

float rainFlashChance(int zone, int frameMs) {
  if (frameMs <= 0) return 0;
  float p = rainFlashRate(zone) * frameMs / 1000.0f;   // flashes per second x seconds per frame
  return p > 1.0f ? 1.0f : p;
}

bool risingEdge(bool now, bool &last) {
  bool edge = now && !last;
  last = now;
  return edge;
}

// ================= wind sequence =================
void windSeqInit(WindSeq &w) { w.step = WIND_IDLE; w.since = 0; }

WindEvent windSeqUpdate(WindSeq &w, bool trigger, bool atTarget, uint32_t now, uint32_t holdMs) {
  switch (w.step) {
    case WIND_IDLE:
      if (trigger) { w.step = WIND_UP; return WEV_START; }
      break;
    case WIND_UP:
      if (atTarget) { w.step = WIND_HOLD; w.since = now; }
      break;
    case WIND_HOLD:
      if (now - w.since >= holdMs) { w.step = WIND_BACK; return WEV_RETURN; }
      break;
    case WIND_BACK:
      if (atTarget) { w.step = WIND_IDLE; return WEV_DONE; }
      break;
  }
  return WEV_NONE;
}

bool windSeqInsideOut(const WindSeq &w) { return w.step == WIND_UP || w.step == WIND_HOLD; }
void windSeqAbort(WindSeq &w) { w.step = WIND_IDLE; }

bool stalled(uint32_t now, uint32_t runStartMs, uint32_t lastEdgeMs, uint32_t graceMs, uint32_t stallMs) {
  if (now - runStartMs < graceMs) return false;
  return now - lastEdgeMs > stallMs;
}

// ================= mechanism =================
// Geometry (mm), from the brief: rib pivot at (48.2, 0), crank radius 18.2, root-link pin at x = 31.4,
// root link 21 long, s offset 1.322 so that s = 0 when fully folded.
float sFromAlpha(float alphaDeg) {
  const float DEG = 3.14159265f / 180.0f;
  float a  = alphaDeg * DEG;
  float cx = 48.2f - 18.2f * cosf(a);
  float cy = -18.2f * sinf(a);
  float dx = cx - 31.4f;
  float yPin = cy - sqrtf(21.0f * 21.0f - dx * dx);
  return 1.322f - yPin;
}

float alphaFromS(float s) {
  if (s <= S_FOLDED)     return ALPHA_MIN;
  if (s >= S_INSIDE_OUT) return ALPHA_MAX;
  // s rises steadily with alpha over the whole range, so halving the interval 30 times pins it to ~0.0001 deg.
  float lo = ALPHA_MIN, hi = ALPHA_MAX;
  for (int i = 0; i < 30; i++) {
    float mid = (lo + hi) / 2;
    if (sFromAlpha(mid) < s) lo = mid; else hi = mid;
  }
  return (lo + hi) / 2;
}

long sToCounts(float s, long strokeCounts) { return lroundf(s / S_STROKE * strokeCounts); }
float countsToS(long counts, long strokeCounts) { return strokeCounts ? counts * S_STROKE / strokeCounts : 0; }

// ================= LED colours =================
static float clamp01(float x) { return x < 0 ? 0 : x > 1 ? 1 : x; }
static uint8_t ch(float v) { return (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v + 0.5f); }   // round + clamp to a channel

RGB rgbScale(RGB c, float k) {
  k = clamp01(k);
  return { ch(c.r * k), ch(c.g * k), ch(c.b * k) };
}

RGB rgbLerp(RGB a, RGB b, float t) {
  t = clamp01(t);
  return { ch(a.r + (b.r - a.r) * t), ch(a.g + (b.g - a.g) * t), ch(a.b + (b.b - a.b) * t) };
}

RGB limitWhite(RGB c, uint8_t maxWhite) {
  uint8_t lo = c.r < c.g ? c.r : c.g;
  if (c.b < lo) lo = c.b;
  if (lo <= maxWhite) return c;
  // Round DOWN here (not to nearest) so the smallest channel never ends up 1 above maxWhite.
  float k = (float)maxWhite / lo;
  return { (uint8_t)(c.r * k), (uint8_t)(c.g * k), (uint8_t)(c.b * k) };
}

RGB sunColour(float pulse) {
  pulse = clamp01(pulse);
  RGB c = rgbLerp(SUN_YELLOW, SUN_ORANGE, pulse * pulse);
  if (pulse > SUN_RED_FROM) c = rgbLerp(c, SUN_RED, (pulse - SUN_RED_FROM) / (1.0f - SUN_RED_FROM));
  return c;
}

RGB rainbowColour(int i, int n) {
  if (n <= 1 || i <= 0) return RAINBOW_COLOURS[0];
  if (i >= n - 1)       return RAINBOW_COLOURS[7];
  float pos = (float)i * 7 / (n - 1);   // 0..7 along the 8 colours
  int k = (int)pos;
  return rgbLerp(RAINBOW_COLOURS[k], RAINBOW_COLOURS[k + 1], pos - k);
}

float currentLimitScale(const RGB *pixels, int n, float budgetMa, float maPerChannel) {
  if (!pixels || n <= 0) return 1.0f;
  float sum = 0;   // total of all channel values
  for (int i = 0; i < n; i++) sum += pixels[i].r + pixels[i].g + pixels[i].b;
  float ma = sum / 255.0f * maPerChannel;
  if (ma <= budgetMa) return 1.0f;
  if (budgetMa <= 0)  return 0.0f;
  return budgetMa / ma;
}

float pulseWave(uint32_t now, uint32_t periodMs, float phase) {
  if (periodMs == 0) return 0;
  // now % periodMs first: a float can't hold big millis() values exactly, the remainder it can
  float t = (float)(now % periodMs) / (float)periodMs + phase;
  return 0.5f - 0.5f * cosf(t * 2.0f * 3.14159265f);
}

float lightningLevel(uint32_t e) {
  // {start ms, end ms, level at start, level at end}: hard flashes with dark gaps, then a fade out.
  // Tune the look here. Gaps between entries are dark.
  static const struct { uint16_t start, end; float from, to; } STEPS[] = {
    {   0,   60, 1.0f, 1.0f},
    { 140,  190, 0.7f, 0.7f},
    { 330,  420, 1.0f, 1.0f},
    { 420,  560, 0.4f, 0.4f},
    { 700,  760, 0.8f, 0.8f},
    { 760, 1200, 0.3f, 0.0f},   // afterglow, ends at LIGHTNING_MS
  };
  if (e >= LIGHTNING_MS) return 0;
  for (const auto &s : STEPS) {
    if (e >= s.start && e < s.end) return s.from + (s.to - s.from) * (float)(e - s.start) / (float)(s.end - s.start);
  }
  return 0;
}
