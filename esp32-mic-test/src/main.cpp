// Gizmo - MAX4466 mic test (Seeed XIAO ESP32-S3). Mic OUT -> D0, VCC -> 3V3, GND -> GND.
//
// Type s + Enter (or wait 5 s after boot) to start:
//   1. 3 s quiet   - stay silent, it measures the room / electrical noise floor
//   2. 30 s record - blow into the mic whenever you like; one live line per 100 ms with a bar
//   3. summary     - every 100 ms slot as a single percentage (0 % = noise floor, 100 % = loudest moment),
//                    a 30-column graph of the whole run, and suggested values for the control-panel code
//
// The level is the RMS swing of the signal (DC bias removed), sampled at 8 kHz.

#include <Arduino.h>

const int   MIC_PIN    = D0;
const int   FS_HZ      = 8000;          // sample rate
const int   SLOT_MS    = 100;           // one reading per 100 ms
const int   QUIET_S    = 3;
const int   RECORD_S   = 30;
const int   SLOTS      = RECORD_S * 1000 / SLOT_MS;

float slotRms[SLOTS];
int   slotClip[SLOTS];

// One slot: sample at FS_HZ for SLOT_MS, return RMS (bias removed). Also reports mean and clipped samples.
float measureSlot(float &mean, int &clipped) {
  const int n = FS_HZ * SLOT_MS / 1000;
  static uint16_t buf[FS_HZ * SLOT_MS / 1000];
  uint32_t next = micros();
  const uint32_t dt = 1000000UL / FS_HZ;
  double sum = 0;
  clipped = 0;
  for (int i = 0; i < n; i++) {
    while ((int32_t)(micros() - next) < 0) {}
    next += dt;
    int v = analogRead(MIC_PIN);
    buf[i] = v; sum += v;
    if (v < 30 || v > 4065) clipped++;
  }
  mean = sum / n;
  double sq = 0;
  for (int i = 0; i < n; i++) { double d = buf[i] - mean; sq += d * d; }
  return sqrt(sq / n);
}

void bar(float pct, int width = 40) {
  int k = (int)(constrain(pct, 0.0f, 100.0f) * width / 100 + 0.5f);
  for (int i = 0; i < width; i++) Serial.print(i < k ? '#' : '.');
}

void runTest() {
  float mean; int clip;

  Serial.printf("\n=== QUIET: stay silent for %d s ===\n", QUIET_S);
  float floorSum = 0, floorMax = 0, meanSum = 0; int nq = QUIET_S * 1000 / SLOT_MS;
  for (int i = 0; i < nq; i++) {
    float r = measureSlot(mean, clip);
    floorSum += r; floorMax = max(floorMax, r); meanSum += mean;
  }
  float noise = floorSum / nq, bias = meanSum / nq;
  Serial.printf("noise floor  rms %.1f (max %.1f)   bias %.0f counts = %.2f V\n", noise, floorMax, bias, bias * 3.3f / 4095);
  if (bias < 300 || bias > 3800) Serial.println("!! bias far from ~1.6 V: OUT not reaching D0, or module not powered");

  Serial.printf("\n=== RECORDING %d s: blow into the mic now and then ===\n", RECORD_S);
  Serial.println("   time    rms  clip  live level (scaled to the loudest so far)");
  float peak = floorMax * 1.5f;
  for (int i = 0; i < SLOTS; i++) {
    float r = measureSlot(mean, clip);
    slotRms[i] = r; slotClip[i] = clip;
    peak = max(peak, r);
    float live = (r - noise) / max(peak - noise, 1.0f) * 100;
    Serial.printf("%6.1fs %6.1f %5d  ", (i + 1) * SLOT_MS / 1000.0f, r, clip); bar(live); Serial.println();
  }

  // ---- summary: a single percentage per slot, 0 % = noise floor, 100 % = loudest slot ----
  float top = noise;
  int topAt = 0, clipTotal = 0;
  for (int i = 0; i < SLOTS; i++) { if (slotRms[i] > top) { top = slotRms[i]; topAt = i; } clipTotal += slotClip[i]; }
  float span = max(top - noise, 1.0f);
  Serial.println("\n=== RESULT: level per 100 ms, 0 % = silence, 100 % = loudest moment ===");
  Serial.println("time_s,percent");
  for (int i = 0; i < SLOTS; i++)
    Serial.printf("%.1f,%d\n", (i + 1) * SLOT_MS / 1000.0f, (int)constrain((slotRms[i] - noise) / span * 100 + 0.5f, 0.0f, 100.0f));

  // 30-column graph, one column per second (max of that second), 10 rows
  Serial.println("\nper second (each column = 1 s, height = loudest moment in that second):");
  int perSec = 1000 / SLOT_MS; int col[RECORD_S];
  for (int s = 0; s < RECORD_S; s++) {
    float m = 0; for (int k = 0; k < perSec; k++) m = max(m, slotRms[s * perSec + k]);
    col[s] = (int)constrain((m - noise) / span * 100 + 0.5f, 0.0f, 100.0f);
  }
  for (int row = 100; row >= 10; row -= 10) {
    Serial.printf("%3d%% |", row);
    for (int s = 0; s < RECORD_S; s++) Serial.print(col[s] >= row ? "#" : " ");
    Serial.println();
  }
  Serial.print("     +"); for (int s = 0; s < RECORD_S; s++) Serial.print(s % 5 == 4 ? '|' : '-'); Serial.println();
  Serial.println("      0    5    10   15   20   25   30 s");

  float ratio = top / max(noise, 0.1f);
  Serial.printf("\nloudest: rms %.1f at %.1f s  |  noise floor %.1f  |  loudest / floor = %.0fx  |  clipped samples %d\n",
                top, (topAt + 1) * SLOT_MS / 1000.0f, noise, ratio, clipTotal);
  if (ratio < 3)       Serial.println("verdict: NOT picking up blowing - check capsule polarity / joints, or turn the gain up");
  else if (ratio < 10) Serial.println("verdict: picks up blowing, but weakly - turn the gain up a little");
  else                 Serial.println("verdict: mic works well");
  if (clipTotal > SLOTS * 20) Serial.println("note: lots of clipping - turn the gain down a bit");
  Serial.printf("for esp32-control-panel-test: MIC_GATE ~ %.1f, MIC_FULL_SCALE ~ %.0f\n",
                constrain(floorMax / max(noise, 0.1f) * 1.3f, 1.5f, 4.0f), max(top - noise * 2.5f, 20.0f));
  Serial.println("\ns + Enter to run again");
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(MIC_PIN, ADC_11db);
  uint32_t t0 = millis();
  while (millis() - t0 < 5000) {                         // wait for the monitor, or start early with s
    if (Serial.available() && Serial.read() == 's') break;
    delay(10);
  }
  Serial.println("\nGizmo mic test (MAX4466 on D0)");
  runTest();
}

void loop() {
  if (Serial.available() && Serial.read() == 's') runTest();
}
