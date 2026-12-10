// Gizmo umbrella - LEDs. See leds.h.
//
// Every frame: each panel draws its animation into a buffer -> each pixel gets the never-white limit and the master
// brightness -> the whole frame is scaled down if the estimated current is over budget -> sent to the strands.
// The colour maths lives in lib/gizmo_logic (umbrella_logic) so it can be tested on the PC.

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include "leds.h"

// ================= SETTINGS =================
const int     NUM_PANELS = 6;
const int     PANEL_LEDS = 20;
const int     BASE_LEDS  = 16;
const uint8_t PANEL_PINS[NUM_PANELS] = {12, 18, 17, 16, 15, 14};   // panels 1-6 clockwise (220R in each data lead)
const uint8_t BASE_PIN   = 42;                                     // base RGB strip (R7 220R on board 1)
// Panels that are actually wired. Only these are drawn, sent and counted in the current budget.
// Set the others to true as they're connected.
const bool    PANEL_CONNECTED[NUM_PANELS] = {true, true, true, true, true, true};

// Colour order = the order the LED chip wants the red/green/blue bytes in. If "t" shows red as green (etc.),
// change it here. NEO_BGR worked on the seed strands before; the base strip may be a different chip.
#define PANEL_COLOUR_ORDER NEO_BGR
#define BASE_COLOUR_ORDER  NEO_BGR

const uint32_t FRAME_MS        = 20;    // 50 frames/s
const float    LED_BUDGET_MA   = 800;   // all LEDs together, motor stopped (2 A supply shared with motor + Bela)
const float    LED_MOVING_MA   = 300;   // all LEDs together, motor running
const float    MA_PER_CHANNEL  = 20;    // one colour of one LED at full = ~20 mA
const uint8_t  MAX_WHITE       = 102;   // never-white rule: the "white part" of any colour is held to 40 %
static uint8_t master         = 167;   // overall brightness 0-255 ("m" command). Lower if it's too bright to look at

// Sun: everything pulses together, with a gentle per-seed shimmer on top. Values tuned in the LED simulator (5 Dec).
const uint32_t SUN_PULSE_MS      = 5050;   // one pulse (trough -> peak -> trough). Shorter = more urgent
const float    SUN_MIN_LEVEL     = 0.36;   // brightness at the trough of a pulse (0-1), before x sun %
const float    SUN_PHASE_SPREAD  = 0.09;   // how far out of step seeds are (0 = all identical, 0.2 = clearly rippling)
const uint32_t SUN_SHIMMER_MS    = 730;    // shimmer speed: one flicker cycle per seed
const float    SUN_SHIMMER_DEPTH = 0.40;   // shimmer strength (0 = none, 0.5 = strong sparkle)

// Rain: seeds flash at random in the four rain colours and fade. Flash rate comes from the zone table.
const float    RAIN_FADE         = 0.87;   // per frame. 0.80 = short sharp drops, 0.93 = long soft drops

// Rainbow: static colours along the strand.
const float    RAINBOW_LEVEL     = 0.70;    // 0-1

// In "force" mode (testing one panel) use these if the real input is off, so there's something to see.
const int      FORCE_SUN_PCT     = 80;
const int      FORCE_ZONE        = 5;

// ================= STATE =================
// All 'static' = private to this file, so names like sunPct/zone can't clash with main.cpp's.
static Adafruit_NeoPixel panelStrip[NUM_PANELS] = {
  {PANEL_LEDS, PANEL_PINS[0], PANEL_COLOUR_ORDER + NEO_KHZ800}, {PANEL_LEDS, PANEL_PINS[1], PANEL_COLOUR_ORDER + NEO_KHZ800},
  {PANEL_LEDS, PANEL_PINS[2], PANEL_COLOUR_ORDER + NEO_KHZ800}, {PANEL_LEDS, PANEL_PINS[3], PANEL_COLOUR_ORDER + NEO_KHZ800},
  {PANEL_LEDS, PANEL_PINS[4], PANEL_COLOUR_ORDER + NEO_KHZ800}, {PANEL_LEDS, PANEL_PINS[5], PANEL_COLOUR_ORDER + NEO_KHZ800},
};
static Adafruit_NeoPixel baseStrip(BASE_LEDS, BASE_PIN, BASE_COLOUR_ORDER + NEO_KHZ800);

static RGB   panelPx[NUM_PANELS][PANEL_LEDS];     // the frame being drawn
static RGB   basePx[BASE_LEDS];
static float seedPhase[NUM_PANELS][PANEL_LEDS];   // random 0-1 per seed: sun shimmer/offset, so seeds don't move in lockstep
static float rainLevel[NUM_PANELS][PANEL_LEDS];   // current brightness of each raindrop (0-1)
static uint8_t rainColour[NUM_PANELS][PANEL_LEDS];

static Weather  weather = WEATHER_IDLE;
static int      sunPct = 0, zone = 1;
static int      forced = -1;                      // -1 normal, else an Anim value
static int      testMode = TEST_OFF;              // colour test / identify replace the animations while on
static int      testStep = -1;                    // colour test: which colour is showing (to print changes)
static bool     motorRunning = false;
static bool     lightningOn = false;
static uint32_t lightningStart = 0;
static uint32_t lastFrame = 0;
static float    lastScale = 1, lastMa = 0;        // for the status line

// ================= ANIMATIONS =================
// Each draws one panel into panelPx[p].

static void drawSun(int p, uint32_t now, int pct) {
  float k = pct / 100.0f;                                   // brightness = sun %
  for (int i = 0; i < PANEL_LEDS; i++) {
    float ph = seedPhase[p][i];
    float pulse   = pulseWave(now, SUN_PULSE_MS, ph * SUN_PHASE_SPREAD);
    float shimmer = 1.0f - SUN_SHIMMER_DEPTH * pulseWave(now, SUN_SHIMMER_MS, ph);
    float level   = (SUN_MIN_LEVEL + (1.0f - SUN_MIN_LEVEL) * pulse) * shimmer * k;
    panelPx[p][i] = rgbScale(sunColour(pulse), level);     // colour goes orange / red at the peak (umbrella_logic)
  }
}

static void drawRain(int p, int z) {
  float chance = rainFlashChance(z, FRAME_MS);             // zone table -> chance per seed per frame
  for (int i = 0; i < PANEL_LEDS; i++) {
    rainLevel[p][i] *= RAIN_FADE;
    // Only start a new drop on a seed that has nearly faded, so drops don't restart mid-fade
    if (rainLevel[p][i] < 0.05f && random(1000000) < chance * 1000000) {
      rainLevel[p][i] = 1.0f;
      rainColour[p][i] = random(4);                         // equal mix of the 4 rain colours
    }
    panelPx[p][i] = rgbScale(RAIN_COLOURS[rainColour[p][i]], rainLevel[p][i]);
  }
}

static void drawRainbow(int p) {
  for (int i = 0; i < PANEL_LEDS; i++) panelPx[p][i] = rgbScale(rainbowColour(i, PANEL_LEDS), RAINBOW_LEVEL);
}

static void drawBase(uint32_t now) {
  float level = 0;
  if (lightningOn) {
    uint32_t e = now - lightningStart;
    if (e >= LIGHTNING_MS) lightningOn = false;
    else level = lightningLevel(e);
  }
  for (int i = 0; i < BASE_LEDS; i++) basePx[i] = rgbScale(LIGHTNING, level);   // off unless lightning
}

// ================= TESTS =================
// Drawn like any other frame (so the current cap still applies), and they stay on until turned off.
static void drawTest(uint32_t now) {
  if (testMode == TEST_COLOUR) {
    static const RGB C[3] = {{90, 0, 0}, {0, 90, 0}, {0, 0, 90}};   // pure colours: easy to judge, low current
    static const char *N[3] = {"RED", "GREEN", "BLUE"};
    int k = (now / 1000) % 3;
    if (k != testStep) { testStep = k; Serial.printf("colour test: %s (wrong colour on a strand -> change its COLOUR_ORDER)\n", N[k]); }
    for (int p = 0; p < NUM_PANELS; p++) for (int i = 0; i < PANEL_LEDS; i++) panelPx[p][i] = C[k];
    for (int i = 0; i < BASE_LEDS; i++) basePx[i] = C[k];
  } else {                                                   // identify: n green seeds = panel n, rest dim blue
    for (int p = 0; p < NUM_PANELS; p++)
      for (int i = 0; i < PANEL_LEDS; i++) panelPx[p][i] = i <= p ? RGB{0, 90, 0} : RGB{0, 0, 15};
    for (int i = 0; i < BASE_LEDS; i++) basePx[i] = i < 7 ? RGB{0, 90, 0} : RGB{0, 0, 15};
  }
}

// ================= OUTPUT =================
// Never-white limit + master brightness on every pixel, then one current cap for the whole frame.
static void showFrame() {
  float sum = 0;                                            // sum of all channel values, connected LEDs only
  for (int p = 0; p < NUM_PANELS; p++) {
    if (!PANEL_CONNECTED[p]) continue;
    for (int i = 0; i < PANEL_LEDS; i++) {
      RGB &c = panelPx[p][i];
      c = rgbScale(limitWhite(c, MAX_WHITE), master / 255.0f);
      sum += c.r + c.g + c.b;
    }
  }
  for (int i = 0; i < BASE_LEDS; i++) {
    RGB &c = basePx[i];
    c = rgbScale(limitWhite(c, MAX_WHITE), master / 255.0f);
    sum += c.r + c.g + c.b;
  }
  // Same estimate as currentLimitScale() in umbrella_logic, done inline because the pixels sit in two buffers.
  float budget = motorRunning ? LED_MOVING_MA : LED_BUDGET_MA;
  lastMa = sum / 255.0f * MA_PER_CHANNEL;
  lastScale = lastMa > budget ? budget / lastMa : 1.0f;

  for (int p = 0; p < NUM_PANELS; p++) {
    if (!PANEL_CONNECTED[p]) continue;
    for (int i = 0; i < PANEL_LEDS; i++) {
      RGB c = rgbScale(panelPx[p][i], lastScale);
      panelStrip[p].setPixelColor(i, c.r, c.g, c.b);
    }
    panelStrip[p].show();
  }
  for (int i = 0; i < BASE_LEDS; i++) {
    RGB c = rgbScale(basePx[i], lastScale);
    baseStrip.setPixelColor(i, c.r, c.g, c.b);
  }
  baseStrip.show();
}

// ================= PUBLIC =================
void ledsBegin() {
  for (int p = 0; p < NUM_PANELS; p++) {
    panelStrip[p].begin(); panelStrip[p].clear(); panelStrip[p].show();
    for (int i = 0; i < PANEL_LEDS; i++) { seedPhase[p][i] = random(1000) / 1000.0f; rainLevel[p][i] = 0; rainColour[p][i] = 0; }
  }
  baseStrip.begin(); baseStrip.clear(); baseStrip.show();
}

void ledsUpdate(uint32_t now) {
  if (now - lastFrame < FRAME_MS) return;
  lastFrame = now;
  if (testMode != TEST_OFF) { drawTest(now); showFrame(); return; }   // tests replace the animations until turned off
  for (int p = 0; p < NUM_PANELS; p++) {
    Anim a = forced >= 0 ? (Anim)forced : panelAnim(weather, p);
    // In force mode, show something even if that input is off
    int pct = (forced >= 0 && sunPct == 0) ? FORCE_SUN_PCT : sunPct;
    int z   = (forced >= 0 && zone < 2)    ? FORCE_ZONE    : zone;
    switch (a) {
      case ANIM_SUN:     drawSun(p, now, pct); break;
      case ANIM_RAIN:    drawRain(p, z); break;
      case ANIM_RAINBOW: drawRainbow(p); break;
      default:           for (int i = 0; i < PANEL_LEDS; i++) { panelPx[p][i] = {0, 0, 0}; rainLevel[p][i] = 0; }
    }
  }
  drawBase(now);
  showFrame();
}

void ledsSetWeather(Weather w, int pct, int z) { weather = w; sunPct = pct; zone = z; }
void ledsForce(int anim) { forced = anim; }
void ledsLightning(uint32_t now) { lightningOn = true; lightningStart = now; }
void ledsSetMotorRunning(bool running) { motorRunning = running; }
void ledsSetMaster(uint8_t level) { master = level; }

int ledsTestMode() { return testMode; }

void ledsTest(int mode) {
  testMode = mode;
  testStep = -1;                                            // print the first colour straight away
  lastFrame = 0;
  if (mode == TEST_COLOUR) Serial.println("colour test ON: every strand cycles RED, GREEN, BLUE (1 s each). t again to stop");
  if (mode == TEST_IDENTIFY) {
    Serial.println("identify ON: panel n lights its first n seeds GREEN, the rest dim BLUE. i again to stop");
    for (int p = 0; p < NUM_PANELS; p++) Serial.printf("  panel %d = GPIO %d -> %d green%s\n", p + 1, PANEL_PINS[p], p + 1, PANEL_CONNECTED[p] ? "" : "  (marked NOT connected: dark)");
    Serial.printf("  base    = GPIO %d -> 7 green\n", BASE_PIN);
  }
  if (mode == TEST_OFF) Serial.println("test off");
}

void ledsPrintStatus() {
  static const char *W[] = {"idle", "sun", "rain", "rainbow"};
  static const char *A[] = {"off", "sun", "rain", "rainbow"};
  Serial.printf("leds: weather %s  sun %d %%  zone %d  force %s  master %d  est %.0f mA x%.2f%s%s\n",
                W[weather], sunPct, zone, forced >= 0 ? A[forced] : "-", master, lastMa, lastScale,
                motorRunning ? "  (motor budget)" : "", lightningOn ? "  LIGHTNING" : "");
}
