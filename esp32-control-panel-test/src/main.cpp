// Gizmo control panel - input test for the Seeed XIAO ESP32-S3. Prints WIND / RAIN / SUN to Serial (115200).
//
//   MAX4466 mic   OUT  -> D0 (GPIO1)   blow on it   -> "WIND START", "WIND 63%" while blowing, "WIND STOP"
//   TEMT6000      SIG  -> D1 (GPIO2)   light/cover  -> "SUN ON" / "SUN OFF" and "SUN 72%"
//   Rotary encoder A -> D2, B -> D4, middle (C) -> GND   turn it -> "RAIN 35%" (5 % per click), "RAIN OFF" at 0
//                       (no 3V3 to the encoder - the XIAO's internal pull-ups are used)
//   LED (+220R)   -> D3 (GPIO4)    "candle": blown out by 0.5 s above 50 % of the calibrated max, fades back on 2 s later.
//                                    Only a fully lit candle can be blown out (ignored while out / relighting).
//   Mic and light sensor powered from 3V3 + GND (never 5V - outputs must stay under 3.3 V).
//   MAX4466 gain = trimpot on the back (25x-125x). For blow detection turn it well down (~1/4 turn from min):
//   blowing right on the mic still swings hard, room noise and supply noise get ~5x smaller.
//
// All on ADC1, so readings keep working once Wi-Fi / ESP-NOW is switched on.
//
// Serial commands (+ Enter):  p  print status now     d  raw-value debug on/off (for tuning the constants)
//                             t  30 s mic test + CALIBRATION: stay quiet 3 s, then blow as hard as you will in use.
//                                The quiet level becomes 0 %, the loudest moment 100 % (saved in flash, survives reboot).
//                             m  mic diagnostic: one CSV line per 20 ms window (samples, DC, min/max, clipping, RMS, <300 Hz RMS)

#include <Arduino.h>
#include <Preferences.h>

// ---------- pins ----------
const int MIC_PIN   = D0;
const int LIGHT_PIN = D1;
const int ENC_A_PIN = D2;
const int ENC_B_PIN = D4;
const int LED_PIN   = D3;

// ---------- mic / wind ----------
const int   MIC_FS_HZ      = 8000;   // mic sample rate (same in normal mode and the t test)
const int   MIC_WINDOW_MS  = 50;     // level measured over this window
const float WIND_ON_PCT    = 25;     // level that counts as blowing...
const float WIND_OFF_PCT   = 15;     // ...and must drop below this to stop
const int   WIND_START_MS  = 500;    // must blow this long to start (ignores claps/taps)
const int   WIND_STOP_MS   = 300;
const float DEFAULT_NOISE  = 10;     // used until you run t once: RMS of a quiet room...
const float DEFAULT_PEAK   = 300;    // ...and of a hard blow (ADC counts)

// ---------- rotary encoder / rain ----------
const int   STEPS_PER_DETENT = 4;    // most encoders: 4 transitions per click (try 2 if one click moves 2 steps)
const int   RAIN_PER_CLICK   = 5;    // % per click
const bool  ENC_REVERSE      = false;// true if clockwise makes it go down

// ---------- light / sun ----------
const int   LIGHT_DARK    = 20;      // raw reading that = 0 %   (tune with d: cover the sensor)
const int   LIGHT_BRIGHT  = 2500;    // raw reading that = 100 % (tune with d: torch / lamp on it)
const float SUN_ON_PCT    = 55;      // brighter than this = SUN ON...
const float SUN_OFF_PCT   = 45;      // ...and darker than this = SUN OFF
const int   SUN_STEP      = 5;       // only report changes of at least this many %

// ---------- candle LED ----------
const float BLOW_OUT_PCT  = 50;      // % of the loudest blow from the t calibration that blows the candle out
const int   BLOW_OUT_MS   = 500;    // must be held this long to blow the LED out
const int   RELIGHT_MS    = 2000;    // LED starts coming back on this long after going out
const int   FADE_IN_MS    = 3000;    // ...and takes this long to fade up to full brightness

bool dbg = false;
int  ledTest = 0;                      // l: 0 normal, 1 LED pin held LOW (no PWM), 2 held HIGH
bool micDiag = false;                  // m: stream one CSV line per mic window

// ================= wind (MAX4466) =================
// Output sits at VCC/2 (~1.65 V) when silent and swings around it. Level = RMS swing (DC bias removed), sampled at
// 8 kHz, mapped exactly like the t test: 0 % = calibrated quiet room, 100 % = loudest blow seen during calibration.
bool  windOn = false;
float micRms = 0, windPct = 0, micMean = 0;
float calNoise = DEFAULT_NOISE, calPeak = DEFAULT_PEAK;
bool  calibrated = false;
uint32_t aboveSince = 0, belowSince = 0, lastWindPrint = 0;
Preferences prefs;

// Sample the mic at MIC_FS_HZ for `ms`, return RMS (bias removed). Shared by normal mode and the t test.
float micWindow(int ms, float &mean, int &clipped, int &lo, int &hi) {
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
  double sq = 0;
  for (int i = 0; i < n; i++) { double d = buf[i] - mean; sq += d * d; }
  return sqrt(sq / n);
}

float levelPct(float rms) { return constrain((rms - calNoise) / max(calPeak - calNoise, 1.0f) * 100.0f, 0.0f, 100.0f); }

float micLevel() {
  int clip, lo, hi;
  micRms = micWindow(MIC_WINDOW_MS, micMean, clip, lo, hi);
  float pct = levelPct(micRms);
  if (micDiag) Serial.printf("MIC,%lu,%.0f,%d,%d,%d,%.1f,%.1f,%.1f,%.0f\n", millis(), micMean, lo, hi, clip, micRms, calNoise, calPeak, pct);
  return pct;
}

void updateWind() {
  float lvl = micLevel();
  windPct += (lvl - windPct) * 0.5f;
  uint32_t now = millis();
  if (!windOn) {
    if (windPct > WIND_ON_PCT) { if (!aboveSince) aboveSince = now; } else aboveSince = 0;
    if (aboveSince && now - aboveSince > (uint32_t)WIND_START_MS) { windOn = true; belowSince = 0; Serial.println("WIND START"); }
  } else {
    if (windPct < WIND_OFF_PCT) { if (!belowSince) belowSince = now; } else belowSince = 0;
    if (belowSince && now - belowSince > (uint32_t)WIND_STOP_MS) { windOn = false; aboveSince = 0; Serial.println("WIND STOP"); }
    else if (now - lastWindPrint > 200) { lastWindPrint = now; Serial.printf("WIND %d%%\n", (int)windPct); }
  }
}

// ================= rain (rotary encoder) =================
// Quadrature state machine on both pins: invalid jumps (contact bounce) count as 0, so no extra debounce is needed.
volatile int encSteps = 0;
volatile uint8_t encState = 0;
void IRAM_ATTR onEnc() {
  static const int8_t table[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
  encState = ((encState << 2) | (digitalRead(ENC_A_PIN) << 1) | digitalRead(ENC_B_PIN)) & 0x0F;
  encSteps += table[encState];
}

int rainPct = 0, lastClicks = 0;

int readAvg(int pin, int n = 8) { long s = 0; for (int i = 0; i < n; i++) s += analogRead(pin); return s / n; }

void updateRain() {
  noInterrupts(); int steps = encSteps; interrupts();
  int clicks = steps / STEPS_PER_DETENT;
  if (clicks == lastClicks) return;
  int d = (clicks - lastClicks) * (ENC_REVERSE ? -1 : 1);
  lastClicks = clicks;
  int pct = constrain(rainPct + d * RAIN_PER_CLICK, 0, 100);
  if (pct == rainPct) return;
  rainPct = pct;
  if (rainPct == 0) Serial.println("RAIN OFF"); else Serial.printf("RAIN %d%%\n", rainPct);
}

// ================= sun (TEMT6000) =================
// Output rises with brightness (0 V dark -> up to 3.3 V very bright).
bool sunOn = false;
float sunPct = -1;
int lastSunPrinted = -100;
int lightRaw = 0;

void updateSun() {
  lightRaw = readAvg(LIGHT_PIN);
  float pct = constrain((lightRaw - LIGHT_DARK) * 100.0f / (LIGHT_BRIGHT - LIGHT_DARK), 0.0f, 100.0f);
  sunPct = sunPct < 0 ? pct : sunPct + (pct - sunPct) * 0.3f;
  bool on = sunOn ? sunPct > SUN_OFF_PCT : sunPct > SUN_ON_PCT;
  if (on != sunOn) { sunOn = on; Serial.println(sunOn ? "SUN ON" : "SUN OFF"); }
  if (abs((int)sunPct - lastSunPrinted) >= SUN_STEP) { lastSunPrinted = (int)sunPct; Serial.printf("SUN %d%%\n", lastSunPrinted); }
}

// ================= candle LED =================
bool ledOn = true;                     // lit or fading back in
bool blowArmed = true;                 // false until the level drops below the threshold again
uint32_t fullSince = 0, outSince = 0, fadeStart = 0;
int ledLevel = -1;                     // last PWM value written

void setLed(int v) { if (v != ledLevel) { ledLevel = v; analogWrite(LED_PIN, v); } }

void updateLed() {
  uint32_t now = millis();
  if (windPct < BLOW_OUT_PCT) blowArmed = true;          // re-arm once the blow has stopped
  if (ledOn && !fadeStart && blowArmed) {               // fully lit: the only state that can be blown out
    if (windPct >= BLOW_OUT_PCT) { if (!fullSince) fullSince = now; } else fullSince = 0;
    if (fullSince && now - fullSince >= (uint32_t)BLOW_OUT_MS) {
      ledOn = false; outSince = now; fullSince = 0; fadeStart = 0; blowArmed = false;
      setLed(0); Serial.println("LED OUT");
      return;
    }
  } else fullSince = 0;                                  // out, relighting or not re-armed: blowing is ignored
  if (ledOn) {
    if (fadeStart) {                   // relighting: ramp up, squared so it looks even to the eye
      float t = (now - fadeStart) / (float)FADE_IN_MS;
      if (t >= 1) { fadeStart = 0; setLed(255); Serial.println("LED ON"); }
      else setLed((int)(t * t * 255 + 0.5f));
    }
  } else if (now - outSince >= (uint32_t)RELIGHT_MS) {
    ledOn = true; fadeStart = now; fullSince = 0;
    Serial.println("LED RELIGHTING");
  }
}

// ================= mic test (t) =================
// 3 s quiet (noise floor) + 30 s recording: blow into the mic, then it prints every 100 ms as a single 0-100 %
// level (0 % = silence, 100 % = loudest moment), a per-second graph, a verdict, and saves quiet = 0 % / loudest = 100 % as the calibration.
// Blocks the rest of the panel while it runs (~35 s).
const int   T_FS_HZ    = MIC_FS_HZ;     // sample rate
const int   T_SLOT_MS    = 100;           // one reading per 100 ms
const int   T_QUIET_S    = 3;
const int   T_RECORD_S   = 30;
const int   T_SLOTS      = T_RECORD_S * 1000 / T_SLOT_MS;

float tSlotRms[T_SLOTS];
int   tSlotClip[T_SLOTS];

// One slot: sample at T_FS_HZ for T_SLOT_MS, return RMS (bias removed). Also reports mean and clipped samples.
float tMeasureSlot(float &mean, int &clipped) { int lo, hi; return micWindow(T_SLOT_MS, mean, clipped, lo, hi); }

void tBar(float pct, int width = 40) {
  int k = (int)(constrain(pct, 0.0f, 100.0f) * width / 100 + 0.5f);
  for (int i = 0; i < width; i++) Serial.print(i < k ? '#' : '.');
}

void runMicTest() {
  float mean; int clip;

  Serial.printf("\n=== QUIET: stay silent for %d s ===\n", T_QUIET_S);
  float floorSum = 0, floorMax = 0, meanSum = 0; int nq = T_QUIET_S * 1000 / T_SLOT_MS;
  for (int i = 0; i < nq; i++) {
    float r = tMeasureSlot(mean, clip);
    floorSum += r; floorMax = max(floorMax, r); meanSum += mean;
  }
  float noise = floorSum / nq, bias = meanSum / nq;
  Serial.printf("noise floor  rms %.1f (max %.1f)   bias %.0f counts = %.2f V\n", noise, floorMax, bias, bias * 3.3f / 4095);
  if (bias < 300 || bias > 3800) Serial.println("!! bias far from ~1.6 V: OUT not reaching D0, or module not powered");

  Serial.printf("\n=== RECORDING %d s: blow into the mic now and then ===\n", T_RECORD_S);
  Serial.println("   time    rms  clip  live level (scaled to the loudest so far)");
  float peak = floorMax * 1.5f;
  for (int i = 0; i < T_SLOTS; i++) {
    float r = tMeasureSlot(mean, clip);
    tSlotRms[i] = r; tSlotClip[i] = clip;
    peak = max(peak, r);
    float live = (r - noise) / max(peak - noise, 1.0f) * 100;
    Serial.printf("%6.1fs %6.1f %5d  ", (i + 1) * T_SLOT_MS / 1000.0f, r, clip); tBar(live); Serial.println();
  }

  // ---- summary: a single percentage per slot, 0 % = noise floor, 100 % = loudest slot ----
  float top = noise;
  int topAt = 0, clipTotal = 0;
  for (int i = 0; i < T_SLOTS; i++) { if (tSlotRms[i] > top) { top = tSlotRms[i]; topAt = i; } clipTotal += tSlotClip[i]; }
  float span = max(top - noise, 1.0f);
  Serial.println("\n=== RESULT: level per 100 ms, 0 % = silence, 100 % = loudest moment ===");
  Serial.println("time_s,percent");
  for (int i = 0; i < T_SLOTS; i++)
    Serial.printf("%.1f,%d\n", (i + 1) * T_SLOT_MS / 1000.0f, (int)constrain((tSlotRms[i] - noise) / span * 100 + 0.5f, 0.0f, 100.0f));

  // 30-column graph, one column per second (max of that second), 10 rows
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
  Serial.printf("\nloudest: rms %.1f at %.1f s  |  noise floor %.1f  |  loudest / floor = %.0fx  |  clipped samples %d\n",
                top, (topAt + 1) * T_SLOT_MS / 1000.0f, noise, ratio, clipTotal);
  if (ratio < 3)       Serial.println("verdict: NOT picking up blowing - check capsule polarity / joints, or turn the gain up");
  else if (ratio < 10) Serial.println("verdict: picks up blowing, but weakly - turn the gain up a little");
  else                 Serial.println("verdict: mic works well");
  if (clipTotal > T_SLOTS * 20) Serial.println("note: lots of clipping - turn the gain down a bit");
  if (ratio >= 3) {
    calNoise = noise; calPeak = top; calibrated = true;
    prefs.begin("mic", false); prefs.putFloat("noise", calNoise); prefs.putFloat("peak", calPeak); prefs.end();
    Serial.printf("CALIBRATED + saved: 0 %% = rms %.1f, 100 %% = rms %.1f  ->  candle blows out above rms %.1f (%.0f %%)\n",
                  calNoise, calPeak, calNoise + (calPeak - calNoise) * BLOW_OUT_PCT / 100, BLOW_OUT_PCT);
  } else Serial.println("calibration NOT changed (no clear blow detected) - fix the mic and run t again");
  aboveSince = belowSince = 0; windPct = 0; windOn = false; blowArmed = true;
  Serial.println("\nt + Enter to run again - back to normal mode");
}


void printAll() {
  Serial.printf("status: WIND %s %d%% | RAIN %d%% | SUN %s %d%% | LED %s\n",
                windOn ? "ON" : "off", (int)windPct, rainPct, sunOn ? "ON" : "off", (int)sunPct, ledOn ? (fadeStart ? "relighting" : "on") : "out");
  Serial.printf("mic: 0 %% = rms %.1f, 100 %% = rms %.1f (%s), blow-out above %.0f %%\n", calNoise, calPeak, calibrated ? "calibrated" : "defaults", BLOW_OUT_PCT);
}

void setup() {
  Serial.begin(115200);
  delay(1500);                         // give USB serial time to connect
  pinMode(LED_PIN, OUTPUT);
  setLed(255);                         // candle starts lit
  analogReadResolution(12);
  for (int p : {MIC_PIN, LIGHT_PIN}) analogSetPinAttenuation(p, ADC_11db);   // full 0-3.3 V range
  Serial.printf("adc check: light %d\n", analogRead(LIGHT_PIN)); Serial.flush();   // if output stops after this,
  Serial.printf("adc check: mic   %d\n", analogRead(MIC_PIN));   Serial.flush();   // that pin hung the ADC
  prefs.begin("mic", true);
  if (prefs.isKey("peak")) { calNoise = prefs.getFloat("noise", DEFAULT_NOISE); calPeak = prefs.getFloat("peak", DEFAULT_PEAK); calibrated = true; }
  prefs.end();
  pinMode(ENC_A_PIN, INPUT_PULLUP); pinMode(ENC_B_PIN, INPUT_PULLUP);
  encState = (digitalRead(ENC_A_PIN) << 1) | digitalRead(ENC_B_PIN);
  attachInterrupt(digitalPinToInterrupt(ENC_A_PIN), onEnc, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B_PIN), onEnc, CHANGE);
  Serial.println("\nGizmo control panel test (XIAO ESP32-S3)");
  Serial.println("  mic D0 / light D1 / encoder D2+D4 / LED D3");
  Serial.println("blow = WIND, turn knob = RAIN, light = SUN.   p = status, d = raw debug, t = 30 s mic test + calibrate");
  if (calibrated) Serial.printf("mic calibration: 0 %% = rms %.1f, 100 %% = rms %.1f, blow-out at %.0f %%\n", calNoise, calPeak, BLOW_OUT_PCT);
  else            Serial.println("mic NOT calibrated yet - press t once (quiet 3 s, then blow hard) to set the levels");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'p') printAll();
    if (c == 'm') { micDiag = !micDiag; if (micDiag) Serial.println("MIC,ms,mean,min,max,clipped,rms,noise,peak,level%"); }
    if (c == 'l') { ledTest = (ledTest + 1) % 3; if (ledTest) { ledcDetachPin(LED_PIN); pinMode(LED_PIN, OUTPUT); digitalWrite(LED_PIN, ledTest == 2); } else { ledLevel = -1; }
                    Serial.printf("LEDTEST %d\n", ledTest); }
    if (c == 'u') {                    // pin test: 0 no pull, 1 internal pull-down, 2 pull-up on the mic pin (~45k)
      static int pull = 0; pull = (pull + 1) % 3;
      gpio_pullup_dis((gpio_num_t)MIC_PIN); gpio_pulldown_dis((gpio_num_t)MIC_PIN);
      if (pull == 1) gpio_pulldown_en((gpio_num_t)MIC_PIN);
      if (pull == 2) gpio_pullup_en((gpio_num_t)MIC_PIN);
      Serial.printf("PULL %d\n", pull);
    }
    if (c == 'r') {                    // raw dump: 4096 back-to-back samples + the time they took
      static uint16_t buf[4096]; uint32_t t0 = micros();
      for (int i = 0; i < 4096; i++) buf[i] = analogRead(MIC_PIN);
      uint32_t us = micros() - t0;
      Serial.printf("RAW,%lu\n", us); for (int i = 0; i < 4096; i++) Serial.println(buf[i]); Serial.println("RAWEND");
    }
    if (c == 't') runMicTest();
    if (c == 'd') { dbg = !dbg; Serial.printf("debug %s\n", dbg ? "on" : "off"); }
  }
  updateWind();                        // ~20 ms (one mic window)
  updateRain();
  updateSun();
  if (!ledTest) updateLed();

  static uint32_t lastDbg = 0;
  if (dbg && millis() - lastDbg > 250) {
    lastDbg = millis();
    Serial.printf("raw  mic rms %4.0f (0%%=%.0f 100%%=%.0f) lvl %3.0f%% blow-out %s | enc steps %d (A%d B%d) | light %4d\n", micRms, calNoise, calPeak, windPct, blowArmed ? "armed" : "wait", encSteps, digitalRead(ENC_A_PIN), digitalRead(ENC_B_PIN), lightRaw);
  }
}
