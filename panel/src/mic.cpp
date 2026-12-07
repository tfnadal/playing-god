// Gizmo panel - mic. See mic.h. Sampling and calibration are the tested code from hardware-tests/control-panel.
//
// The MAX4466 output sits at VCC/2 (~1.65 V) when silent and swings around it. Level = RMS swing (DC bias removed),
// sampled at 8 kHz. All on ADC1, so readings keep working with Wi-Fi / ESP-NOW on.
// MAX4466 gain = trimpot on the back. For blow detection turn it well down (~1/4 turn from min).

#include <Arduino.h>
#include <Preferences.h>
#include "mic.h"
#include "panel_logic.h"   // highPass, steadiness, sustainedPeak

static const int   MIC_PIN       = D0;
static const int   MIC_FS_HZ     = 8000;   // sample rate (same in normal mode and the t test)
static const int   MIC_WINDOW_MS = 50;     // level measured over this window
static const float HPF_HZ        = 150;    // high-pass cutoff: below this is bump thump / settling drift, above is breath
static const int   SUB_BLOCKS    = 5;      // each window split into this many pieces (10 ms) for the steadiness test
static const float DEFAULT_NOISE = 10;     // used until you run t once: RMS of a quiet room...
static const float DEFAULT_PEAK  = 300;    // ...and of a hard blow (ADC counts)

static float calNoise = DEFAULT_NOISE, calPeak = DEFAULT_PEAK;
static bool  calibrated = false;
static bool  diag = false;
static float lastRms = 0;
static float lastSteady = 1;            // last window's steadiness (0-1)
static Preferences prefs;

// Sample at MIC_FS_HZ for `ms`, return RMS (bias removed). Shared by normal mode and the t test.
// Sample at MIC_FS_HZ for `ms`. Returns the RMS of the HIGH-PASSED signal (bump thump and DC drift removed), and
// `steady` = quietest / loudest of SUB_BLOCKS equal pieces (blowing stays high, a knock is one loud piece).
// `mean`, `lo`, `hi`, `clipped` describe the raw samples (for the diagnostics). Shared by normal mode and the t test.
static float micWindow(int ms, float &mean, int &clipped, int &lo, int &hi, float &steady) {
  static uint16_t buf[MIC_FS_HZ / 10];                     // up to 100 ms
  const int n = min(MIC_FS_HZ * ms / 1000, MIC_FS_HZ / 10);
  const uint32_t dt = 1000000UL / MIC_FS_HZ;
  uint32_t next = micros();
  double sum = 0; clipped = 0; lo = 4095; hi = 0;
  for (int i = 0; i < n; i++) {
    while ((int32_t)(micros() - next) < 0) {}
    next += dt;
    int v = analogRead(MIC_PIN);
    buf[i] = v; sum += v; lo = min(lo, v); hi = max(hi, v);
    if (v < 30 || v > 4065) clipped++;
  }
  mean = sum / n;
  // Filter starts fresh each window from the first sample, so the gap between windows can't add a fake step
  // (the filter settles in ~1 ms, under 10 samples).
  HighPass hp; highPassInit(hp, HPF_HZ, MIC_FS_HZ);
  hp.prevX = buf[0];
  float sub[SUB_BLOCKS] = {0};
  const int per = n / SUB_BLOCKS;
  double sq = 0;
  for (int i = 0; i < n; i++) {
    float y = highPassStep(hp, buf[i]);
    sq += (double)y * y;
    int b = per > 0 ? i / per : 0;
    if (b < SUB_BLOCKS) sub[b] += y * y;
  }
  for (int b = 0; b < SUB_BLOCKS; b++) sub[b] = per > 0 ? sqrtf(sub[b] / per) : 0;
  steady = steadiness(sub, SUB_BLOCKS);
  return sqrt(sq / n);
}

static float levelPct(float rms) { return constrain((rms - calNoise) / max(calPeak - calNoise, 1.0f) * 100.0f, 0.0f, 100.0f); }

void micBegin() {
  analogSetPinAttenuation(MIC_PIN, ADC_11db);              // full 0-3.3 V range
  prefs.begin("mic2", true);   // "mic2": filtered levels - the old raw calibration doesn't apply
  if (prefs.isKey("peak")) { calNoise = prefs.getFloat("noise", DEFAULT_NOISE); calPeak = prefs.getFloat("peak", DEFAULT_PEAK); calibrated = true; }
  prefs.end();
}

float micLevelPct() {
  float mean; int clip, lo, hi;
  lastRms = micWindow(MIC_WINDOW_MS, mean, clip, lo, hi, lastSteady);
  float pct = levelPct(lastRms);
  if (diag) Serial.printf("MIC,%lu,%.0f,%d,%d,%d,%.1f,%.1f,%.1f,%.0f,%.2f\n", millis(), mean, lo, hi, clip, lastRms, calNoise, calPeak, pct, lastSteady);
  return pct;
}

float micRms() { return lastRms; }
float micSteadiness() { return lastSteady; }

void micToggleDiag() { diag = !diag; if (diag) Serial.println("MIC,ms,mean,min,max,clipped,rms,noise,peak,level%,steady"); }

void micPrintCalibration() {
  Serial.printf("mic: 0 %% = rms %.1f, 100 %% = rms %.1f (%s)\n", calNoise, calPeak, calibrated ? "calibrated" : "defaults - run t");
}

void micRawDump() {                                        // 4096 back-to-back samples + the time they took
  static uint16_t buf[4096]; uint32_t t0 = micros();
  for (int i = 0; i < 4096; i++) buf[i] = analogRead(MIC_PIN);
  uint32_t us = micros() - t0;
  Serial.printf("RAW,%lu\n", us); for (int i = 0; i < 4096; i++) Serial.println(buf[i]); Serial.println("RAWEND");
}

// ================= mic test + calibration (t) =================
// 3 s quiet (noise floor) + 30 s recording: blow into the mic now and then. Prints every 100 ms, a per-second graph
// and a verdict, and saves quiet = 0 % / loudest = 100 % as the calibration. Blocks the panel for ~35 s.
static const int T_SLOT_MS  = 100;
static const int T_QUIET_S  = 3;
static const int T_RECORD_S = 30;
static const int T_SLOTS    = T_RECORD_S * 1000 / T_SLOT_MS;
static float tSlotRms[T_SLOTS];
static int   tSlotClip[T_SLOTS];

static float tMeasureSlot(float &mean, int &clipped) { int lo, hi; float st; return micWindow(T_SLOT_MS, mean, clipped, lo, hi, st); }
static void tBar(float pct, int width = 40) {
  int k = (int)(constrain(pct, 0.0f, 100.0f) * width / 100 + 0.5f);
  for (int i = 0; i < width; i++) Serial.print(i < k ? '#' : '.');
}

void micRunTest() {
  float mean; int clip;
  Serial.printf("\n=== QUIET: stay silent for %d s ===\n", T_QUIET_S);
  float floorSum = 0, floorMax = 0, meanSum = 0; int nq = T_QUIET_S * 1000 / T_SLOT_MS;
  for (int i = 0; i < nq; i++) { float r = tMeasureSlot(mean, clip); floorSum += r; floorMax = max(floorMax, r); meanSum += mean; }
  float noise = floorSum / nq, bias = meanSum / nq;
  Serial.printf("noise floor  rms %.1f (max %.1f)   bias %.0f counts = %.2f V\n", noise, floorMax, bias, bias * 3.3f / 4095);
  if (bias < 300 || bias > 3800) Serial.println("!! bias far from ~1.6 V: OUT not reaching D0, or module not powered");

  Serial.printf("\n=== RECORDING %d s: blow into the mic now and then ===\n", T_RECORD_S);
  Serial.println("   time    rms  clip  live level (scaled to the loudest so far)");
  float peak = floorMax * 1.5f;
  for (int i = 0; i < T_SLOTS; i++) {
    float r = tMeasureSlot(mean, clip);
    tSlotRms[i] = r; tSlotClip[i] = clip; peak = max(peak, r);
    float live = (r - noise) / max(peak - noise, 1.0f) * 100;
    Serial.printf("%6.1fs %6.1f %5d  ", (i + 1) * T_SLOT_MS / 1000.0f, r, clip); tBar(live); Serial.println();
  }

  // 100 % = the loudest blow HELD for 0.5 s (5 slots), not the loudest instant: a bump during the test can't set it.
  float loudest = noise; int topAt = 0, clipTotal = 0;
  for (int i = 0; i < T_SLOTS; i++) { if (tSlotRms[i] > loudest) { loudest = tSlotRms[i]; topAt = i; } clipTotal += tSlotClip[i]; }
  float top = max(sustainedPeak(tSlotRms, T_SLOTS, 500 / T_SLOT_MS), noise);
  float span = max(top - noise, 1.0f);
  Serial.println("\nper second (each column = 1 s, height = loudest moment in that second):");
  int perSec = 1000 / T_SLOT_MS; int col[T_RECORD_S];
  for (int s = 0; s < T_RECORD_S; s++) {
    float m = 0; for (int k = 0; k < perSec; k++) m = max(m, tSlotRms[s * perSec + k]);
    col[s] = (int)constrain((m - noise) / span * 100 + 0.5f, 0.0f, 100.0f);
  }
  for (int row = 100; row >= 10; row -= 10) {
    Serial.printf("%3d%% |", row);
    for (int s = 0; s < T_RECORD_S; s++) Serial.print(col[s] >= row ? "#" : " ");
    Serial.println();
  }
  Serial.print("     +"); for (int s = 0; s < T_RECORD_S; s++) Serial.print(s % 5 == 4 ? '|' : '-'); Serial.println();
  Serial.println("      0    5    10   15   20   25   30 s");

  float ratio = top / max(noise, 0.1f);
  Serial.printf("\nloudest moment: rms %.1f at %.1f s  |  loudest HELD 0.5 s: rms %.1f (= 100 %%)  |  noise floor %.1f  |  held / floor = %.0fx  |  clipped %d\n",
                loudest, (topAt + 1) * T_SLOT_MS / 1000.0f, top, noise, ratio, clipTotal);
  if (loudest > top * 2) Serial.println("note: the loudest moment was a short spike (a bump?) - ignored, 100 % uses the held blow");
  if (ratio < 3)       Serial.println("verdict: NOT picking up blowing - check capsule polarity / joints, or turn the gain up");
  else if (ratio < 10) Serial.println("verdict: picks up blowing, but weakly - turn the gain up a little");
  else                 Serial.println("verdict: mic works well");
  if (clipTotal > T_SLOTS * 20) Serial.println("note: lots of clipping - turn the gain down a bit");
  if (ratio >= 3) {
    calNoise = noise; calPeak = top; calibrated = true;
    prefs.begin("mic2", false); prefs.putFloat("noise", calNoise); prefs.putFloat("peak", calPeak); prefs.end();
    Serial.printf("CALIBRATED + saved: 0 %% = rms %.1f, 100 %% = rms %.1f\n", calNoise, calPeak);
  } else Serial.println("calibration NOT changed (no clear blow detected) - fix the mic and run t again");
}
