// Gizmo umbrella - motor. See motor.h.
//
// Built from the arrow-key jog, which is the one thing that always worked: constant power with a soft start.
// No targets to creep up on, no slow zones, no boosting:
//   - runs to an END stop until the encoder stops changing (END_STILL_MS with under END_MIN_COUNTS of movement)
//   - runs to OPEN until the count passes the saved open position
//
// Why "encoder stopped" is trustworthy now: the earlier false stops were the driver cutting out on instant
// full-power starts (fixed by the soft start, 5 Dec), not the mechanism or the encoder.
//
// Safety: driver FAULT held low for FAULT_HOLD_MS (short pulses are just current-limit chopping), and MAX_RUN_MS.

#include <Arduino.h>
#include <Preferences.h>
#include "motor.h"
#include "umbrella_logic.h"   // countsToS, alphaFromS

// ================= SETTINGS =================
static const int PIN_EN = 6, PIN_PH = 7, PIN_SLEEP = 21, PIN_FAULT = 4, PIN_CS = 10, PIN_ENC_A = 1, PIN_ENC_B = 2;
static const int   DOWN_PH       = HIGH;    // PH level that moves the nut DOWN (opens). Swap if DOWN arrow goes up
static const int   ENC_SIGN      = -1;      // +1 or -1 so the count goes UP as the nut goes DOWN
static const long  STROKE_COUNTS = 30000;   // folded -> inside-out, only used to print an approximate mm / angle
static const long  DEFAULT_OPEN  = 19521;   // used until you set "o"

static const int      JOG_PCT    = 60;      // PWM % while holding an arrow
static const int      RUN_PCT    = 60;      // PWM % for every run (wind, fold, open). 100 % also works with the soft
                                            // start (tested 5 Dec) - raise it for a faster, more dramatic flip
static const uint32_t RAMP_MS    = 300;     // soft start: 0 -> full power over this long. Instant starts trip the driver

static const uint32_t END_GRACE_MS   = 600;   // don't look for an end until the motor has had time to get going
static const uint32_t END_STILL_MS   = 300;   // the count barely moving for this long = at an end stop...
static const long     END_MIN_COUNTS = 30;    // ..."barely" = fewer counts than this in that time (ignores jitter)

static const uint32_t FAULT_GRACE   = 5;      // ignore FAULT this long after waking the driver (~1 ms wake-up)
static const uint32_t FAULT_HOLD_MS = 1000;   // FAULT low this long = real fault. Shorter = current-limit chopping
static const uint32_t MAX_RUN_MS    = 20000;  // no single run should take this long
static const bool     RESTORE_POSITION = true;   // after a power cycle, carry on from the last clean stop

// ================= ENCODER =================
static volatile long enc = 0;
static void IRAM_ATTR onA() { enc += (digitalRead(PIN_ENC_A) == digitalRead(PIN_ENC_B)) ? 1 : -1; }
static void IRAM_ATTR onB() { enc += (digitalRead(PIN_ENC_A) != digitalRead(PIN_ENC_B)) ? 1 : -1; }
static long count() { noInterrupts(); long c = enc; interrupts(); return c * ENC_SIGN; }
static void setCount(long c) { noInterrupts(); enc = c * ENC_SIGN; interrupts(); }

// ================= PWM (core 2.x and 3.x) =================
static const int PWM_TOP = 1023;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwmSetup() { ledcAttach(PIN_EN, 20000, 10); }
static void pwm(int d) { ledcWrite(PIN_EN, d); }
#else
static void pwmSetup() { ledcSetup(0, 20000, 10); ledcAttachPin(PIN_EN, 0); }
static void pwm(int d) { ledcWrite(0, d); }
#endif

// ================= STATE =================
// What the current run is heading for: an end stop (found by the encoder), or the open position (a count).
enum Mode { M_IDLE, M_JOG, M_TO_END, M_TO_OPEN };
static Mode     mode = M_IDLE;
static int      dir = 0;               // +1 down, -1 up
static bool     homed = false;
static bool     error = false;
static bool     arrived = false;       // the last motorGoTo finished
static long     posOpen = DEFAULT_OPEN;
static long     lastInside = -1;       // where inside-out was last found (for the status line only)
static uint32_t runStart = 0, faultSince = 0;
static long     stillCount = 0;        // end detection: count at the start of the current "still" window...
static uint32_t stillMs = 0;           // ...and when that window started
static Preferences prefs;

static float amps() { return analogReadMilliVolts(PIN_CS) * 2 / 1100.0f; }   // 1.1 V/A through the 10k/10k divider

static void savePosition(bool valid) { // valid = false while moving, so a power cut mid-run isn't restored
  if (!homed) return;
  prefs.putLong("pos", count());
  prefs.putBool("valid", valid);
}

// Start a run (or jog) in direction d. The power ramps up in motorUpdate().
static void start(Mode m, int d, uint32_t now) {
  if (mode == M_IDLE) savePosition(false);
  error = false; arrived = false;
  mode = m; dir = d;
  runStart = now; faultSince = 0;
  stillCount = count(); stillMs = now;
  digitalWrite(PIN_SLEEP, HIGH);
  digitalWrite(PIN_PH, d > 0 ? DOWN_PH : !DOWN_PH);
  pwm(0);
}

void motorStop(const char *why) {
  bool wasRunning = mode != M_IDLE;
  pwm(0);
  digitalWrite(PIN_SLEEP, LOW);         // driver asleep; the self-locking screw holds the canopy
  mode = M_IDLE; dir = 0;
  if (wasRunning) savePosition(true);
  if (why) { Serial.printf("motor stop: %s\n", why); motorPrintStatus(); }
}

static void fail(const char *why) { error = true; motorStop(why); }
static void finish() { arrived = true; motorStop(nullptr); }

// ================= PUBLIC =================
void motorBegin() {
  pinMode(PIN_SLEEP, OUTPUT); digitalWrite(PIN_SLEEP, LOW);
  pinMode(PIN_PH, OUTPUT);
  pinMode(PIN_FAULT, INPUT_PULLUP);
  pinMode(PIN_ENC_A, INPUT_PULLUP); pinMode(PIN_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), onB, CHANGE);
  pwmSetup(); pwm(0);

  prefs.begin("motor", false);
  posOpen = prefs.getLong("open", DEFAULT_OPEN);
  Serial.printf("motor: open = %ld counts from folded%s\n", posOpen, prefs.isKey("open") ? "" : " (default - set it with o)");
  if (RESTORE_POSITION && prefs.getBool("valid", false)) {
    setCount(prefs.getLong("pos", 0));
    homed = true;
    Serial.printf("motor: position restored from the last stop (%ld counts). h re-homes if it's off\n", count());
  } else {
    Serial.println("motor: position unknown - h to home (runs up to folded)");
  }
}

void motorJog(int d, uint32_t now) { start(M_JOG, d, now); }

bool motorGoTo(NamedPos p, uint32_t now) {
  if (p == POS_FOLDED) { start(M_TO_END, -1, now); return true; }   // also homes: 0 is set when it gets there
  if (p == POS_INSIDE) { start(M_TO_END, +1, now); return true; }
  // open: a saved count, so the position has to be known
  if (!homed) { Serial.println("position unknown - h first (runs up to folded and sets 0)"); return false; }
  long c = count();
  if (labs(posOpen - c) < END_MIN_COUNTS) { arrived = true; error = false; return true; }    // already there
  start(M_TO_OPEN, posOpen > c ? +1 : -1, now);
  return true;
}

void motorSetOpenHere() {
  if (!homed) { Serial.println("home first (h), then set open"); return; }
  posOpen = count();
  prefs.putLong("open", posOpen);
  Serial.printf("open set here (%ld counts), saved\n", posOpen);
}

void motorSetFoldedHere() {
  if (motorBusy()) motorStop(nullptr);
  setCount(0); homed = true; error = false;
  savePosition(true);
  Serial.println("folded set here (0)");
}

void motorUpdate(uint32_t now) {
  if (mode == M_IDLE) return;

  // ---- power: soft start, then constant (exactly like the arrow-key jog) ----
  int pct = mode == M_JOG ? JOG_PCT : RUN_PCT;
  float ramp = now - runStart < RAMP_MS ? (float)(now - runStart) / RAMP_MS : 1.0f;
  pwm((int)(pct * ramp * PWM_TOP / 100));

  // ---- safety ----
  bool faultLow = digitalRead(PIN_FAULT) == LOW && now - runStart > FAULT_GRACE;
  if (faultLow && !faultSince) faultSince = now;
  if (!faultLow) faultSince = 0;
  if (faultSince && now - faultSince > FAULT_HOLD_MS) { fail("driver FAULT held low (overcurrent / overheating / supply dip)"); return; }
  if (now - runStart > MAX_RUN_MS) { fail("ran too long"); return; }
  if (mode == M_JOG) return;            // jogs run until the arrow is released

  long c = count();

  // ---- open: stop once the count reaches or passes it ----
  if (mode == M_TO_OPEN && ((dir > 0 && c >= posOpen) || (dir < 0 && c <= posOpen))) { finish(); return; }

  // ---- end detection: the count has barely moved for END_STILL_MS ----
  if (labs(c - stillCount) >= END_MIN_COUNTS) { stillCount = c; stillMs = now; }   // still moving: restart the window
  if (now - runStart > END_GRACE_MS && now - stillMs > END_STILL_MS) {
    if (mode == M_TO_END && dir < 0) {  // folded: this IS zero, which also undoes any counts lost along the way
      Serial.printf("motor: folded end reached (count was %ld) -> 0\n", c);
      setCount(0); homed = true;
    } else if (mode == M_TO_END) {
      lastInside = c;
      Serial.printf("motor: inside-out end reached at %ld\n", c);
    } else {                            // stopped before reaching open: something's in the way
      Serial.printf("motor: stopped at %ld before reaching open (%ld)\n", c, posOpen);
    }
    finish();
  }
}

bool  motorHomed()    { return homed; }
bool  motorBusy()     { return mode != M_IDLE; }
bool  motorError()    { return error; }
bool  motorAtTarget() { return mode == M_IDLE && !error && arrived; }
float motorPos()      { return countsToS(count(), STROKE_COUNTS); }

void motorPrintStatus() {
  static const char *M[] = {"stopped", "jogging", "running to end", "running to open"};
  float s = motorPos();
  Serial.printf("motor: count %ld (~%.1f mm, rib %+.0f deg)  [folded 0, open %ld, inside-out last at %ld]  %s%s%s%s  CS %.2f A\n",
                count(), s, alphaFromS(s), posOpen, lastInside, M[mode],
                mode != M_IDLE ? (dir > 0 ? " down" : " up") : "",
                homed ? "" : "  POSITION UNKNOWN (h)", error ? "  ERROR" : "", amps());
}
