// Gizmo - umbrella logic (ESP32-S3 Thing Plus). Pure functions: no pins, no millis(), no NeoPixel library -
// the caller passes everything in, so it can all be tested on a PC.
// Times are uint32_t ms from millis(); differences are (now - then), which survives the millis() wrap.

#pragma once
#include <stdint.h>

// ================= weather =================
// Which weather is showing. Wind is NOT a mode: it runs on top of whatever is showing (base strip + movement).
enum Weather { WEATHER_IDLE, WEATHER_SUN, WEATHER_RAIN, WEATHER_RAINBOW };
// sunOn = the sun is "active" (panel_logic sunActive, done on the umbrella from the sun %). Rain is on for zone 2-8.
// Idle = everything off (LEDs and sound).
Weather weatherMode(bool sunOn, int zone);

// What one panel (0-5, clockwise from panel 1) shows. In the rainbow state (panel numbers 1-6): rainbow on
// panels 2 and 5 (opposite each other), sun on 1 and 6, rain on 3 and 4 - sun and rain sit on either side.
// Out-of-range panel numbers get ANIM_OFF.
enum Anim { ANIM_OFF, ANIM_SUN, ANIM_RAIN, ANIM_RAINBOW };
Anim panelAnim(Weather w, int panel);

// Rain: flashes per NeoPixel per second for a zone (table in the brief: 1 off, 2 0.5 ... 5 2.0 ... 8 0.5).
// Out-of-range zones give 0.
float rainFlashRate(int zone);
// Chance (0-1) that one pixel starts a flash in one animation frame of frameMs. rate x frame time, capped at 1.
float rainFlashChance(int zone, int frameMs);

// Rising edge: true only when `now` is true and `last` was false. Updates last.
// Used for wind 0 -> 1 from the panel: heartbeats repeating wind=1 don't re-trigger.
bool risingEdge(bool now, bool &last);

// ================= wind movement sequence =================
// IDLE --trigger--> UP (drive to inside-out) --at target--> HOLD (holdMs) --> BACK (drive to open) --at target--> IDLE
// The caller drives the motor towards windSeqInsideOut() ? inside-out : open, and passes atTarget for THAT target.
// A trigger while the sequence is already running is ignored.
enum WindStep  { WIND_IDLE, WIND_UP, WIND_HOLD, WIND_BACK };
enum WindEvent { WEV_NONE, WEV_START, WEV_RETURN, WEV_DONE };   // RETURN -> send "WIND RETURN", DONE -> "WIND DONE"
struct WindSeq {
  WindStep step;
  uint32_t since;      // when HOLD started
};
void      windSeqInit(WindSeq &w);
WindEvent windSeqUpdate(WindSeq &w, bool trigger, bool atTarget, uint32_t now, uint32_t holdMs);
bool      windSeqInsideOut(const WindSeq &w);   // true in UP and HOLD
void      windSeqAbort(WindSeq &w);             // stall / fault: back to IDLE (the caller sends "WIND DONE" so the candle relights)

// Stall check while driving: no encoder edge for stallMs. Ignored for the first graceMs of a run so the motor has
// time to start turning.
bool stalled(uint32_t now, uint32_t runStartMs, uint32_t lastEdgeMs, uint32_t graceMs, uint32_t stallMs);

// ================= mechanism =================
// s = nut travel DOWN from fully folded (mm). alpha = segment-1 angle (deg). Values from the brief, section 4.2.
const float S_FOLDED     = 0.0f;     // alpha -78
const float S_OPEN       = 22.28f;   // alpha 0, ribs flat - normal rest
const float S_INSIDE_OUT = 34.24f;   // alpha +42
const float S_STROKE     = 34.24f;
const float ALPHA_MIN    = -78.0f;
const float ALPHA_MAX    = 42.0f;

// Linkage formula from the brief. Valid for alpha -78..+42.
float sFromAlpha(float alphaDeg);
// Inverse, by bisection (the formula can't be flipped neatly). s is clamped to the stroke first.
float alphaFromS(float s);
// mm <-> encoder counts, assuming counts are linear in s: 0 counts = folded, strokeCounts = inside-out.
long  sToCounts(float s, long strokeCounts);
float countsToS(long counts, long strokeCounts);

// ================= LED colours =================
// All colours are RGB. The design doc lists them as GBR (G, B, R); these are converted, same light.
struct RGB { uint8_t r, g, b; };

const RGB SUN_YELLOW = {255, 180, 0};   // base, always
const RGB SUN_ORANGE = {127, 25, 0};    // more of it at the peak of each pulse
const RGB SUN_RED    = {255, 5, 0};     // only at the very peak
const RGB RAIN_COLOURS[4]    = { {0, 0, 180}, {0, 130, 130}, {0, 20, 80}, {180, 0, 255} };   // dark blue, teal, light blue, purple
const RGB RAINBOW_COLOURS[8] = { {255, 0, 0}, {255, 60, 0}, {255, 180, 0}, {0, 255, 0},     // red, orange, yellow, green
                                 {0, 130, 130}, {0, 20, 255}, {150, 0, 240}, {255, 0, 100} };// teal, blue, violet, pink
const RGB LIGHTNING  = {100, 100, 100};  // "white", ~40 % per channel - the LEDs must never be full white

const float SUN_RED_FROM = 0.85f;        // pulse level above which red starts mixing in ("very peak")

RGB rgbScale(RGB c, float k);            // k clamped to 0-1
RGB rgbLerp(RGB a, RGB b, float t);      // t clamped to 0-1: 0 = a, 1 = b
// Never-white rule: the "white part" of a colour is its smallest channel. If that's above maxWhite, the whole colour
// is scaled down (keeping its hue) so the smallest channel = maxWhite. Colours with any channel <= maxWhite pass unchanged.
RGB limitWhite(RGB c, uint8_t maxWhite);
// Sun colour for a pulse level 0-1 (0 = trough, 1 = peak): yellow, blending to orange towards the peak
// (squared, so it stays mostly yellow), with red mixed in only above SUN_RED_FROM.
RGB sunColour(float pulse);
// Rainbow along a strand: pixel i of n gets a smooth blend through the 8 colours, red at i=0, pink at i=n-1.
RGB rainbowColour(int i, int n);
// Smooth 0-1 pulse: 0 at the trough, 1 at the peak, one cycle every periodMs. phase (0-1) shifts it, so pixels can
// be slightly out of step with each other. periodMs = 0 gives 0.
float pulseWave(uint32_t now, uint32_t periodMs, float phase);
// Lightning on the base strip: fixed flicker pattern (a few hard flashes, then a fading afterglow).
// Brightness 0-1 for the time since the strike; 0 from LIGHTNING_MS onwards.
const uint32_t LIGHTNING_MS = 1200;
float lightningLevel(uint32_t elapsedMs);
// Current cap: factor 0-1 to multiply every pixel by so the estimated total current stays <= budgetMa.
// Estimate = sum over all channels of (value / 255) * maPerChannel. Returns 1 if already under budget.
float currentLimitScale(const RGB *pixels, int n, float budgetMa, float maPerChannel);
