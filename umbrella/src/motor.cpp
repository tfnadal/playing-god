// Gizmo umbrella - motor. See motor.h.
//
// Control is deliberately simple: full speed towards the target, slow speed for the last SLOW_ZONE counts, stop
// inside DEADBAND. No PID: the lead screw is self-locking, so once stopped it stays put, and a small overshoot
// doesn't matter for an umbrella. Everything is in encoder counts, measured from folded (0).
//
// Safety, checked every loop while driving (each prints why it stopped):
//   stall   - no encoder edge for STALL_MS (jammed, friction, or the encoder unplugged)
//   FAULT   - driver FAULT pin held low for FAULT_HOLD_MS (overcurrent, overheating, supply dip)
//   timeout - one move running longer than MAX_RUN_MS
//   runaway - the distance to the target growing instead of shrinking (direction or encoder sign wrong)

#include <Arduino.h>
#include <Preferences.h>
#include "motor.h"
#include "umbrella_logic.h"   // sToCounts, countsToS, alphaFromS, stalled, S_* positions

// ================= SETTINGS =================
static const int PIN_EN = 6, PIN_PH = 7, PIN_SLEEP = 21, PIN_FAULT = 4, PIN_CS = 10, PIN_ENC_A = 1, PIN_ENC_B = 2;
static const int   DOWN_PH       = HIGH;    // PH level that moves the nut DOWN (opens). Swap if DOWN arrow goes up
static const int   ENC_SIGN      = -1;      // +1 or -1 so the count goes UP as the nut goes DOWN. Phase 0 test: raw
                                            // count rose going up, hence -1. If "p" shows it falling on DOWN, flip it
static const long  STROKE_COUNTS = 30000;   // folded -> inside-out, only used for mm <-> counts in "g 15" and printing
static const long  DEFAULT_OPEN   = 19521;  // used until you set "o" (= 22.28 mm of 34.24 mm x 30000)
static const long  DEFAULT_INSIDE = 29562;  // used until you set "u" (0.5 mm inside the measured end)

static const int   JOG_PCT       = 60;      // PWM % while holding an arrow (60 % worked in the Phase 0 test)
static const int   MOVE_PCT      = 70;      // PWM % for normal moves
static const int   SLOW_PCT      = 45;      // PWM % for the last SLOW_ZONE counts. Raise if it stalls near targets
static const long  SLOW_ZONE     = 1300;    // ~1.5 mm
static const long  DEADBAND      = 90;      // ~0.1 mm: "arrived"

static const uint32_t STALL_MS      = 300;    // no encoder edge this long while driving = stalled
static const uint32_t START_GRACE   = 250;    // ...ignored for this long after starting, so the motor can spin up
static const uint32_t FAULT_GRACE   = 5;      // ignore FAULT this long after waking the driver (~1 ms wake-up)
static const uint32_t FAULT_HOLD_MS = 20;     // FAULT must stay low this long (short blips = PWM noise, ignored)
static const uint32_t MAX_RUN_MS    = 20000;  // no single move should take this long
static const long     RUNAWAY       = 2000;   // counts the error may grow by before we decide it's going the wrong way
static const bool     RESTORE_POSITION = true;   // after a power cycle, carry on from the last clean stop

// ================= ENCODER =================
// Interrupt on every edge of A and B = 4 counts per pulse.
static volatile long     enc = 0;
static volatile uint32_t lastEdgeMs = 0;
static void IRAM_ATTR onA() { enc += (digitalRead(PIN_ENC_A) == digitalRead(PIN_ENC_B)) ? 1 : -1; lastEdgeMs = millis(); }
static void IRAM_ATTR onB() { enc += (digitalRead(PIN_ENC_A) != digitalRead(PIN_ENC_B)) ? 1 : -1; lastEdgeMs = millis(); }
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
enum Mode { M_IDLE, M_MOVING, M_JOGGING };
static Mode     mode = M_IDLE;
static bool     homed = false;
static bool     error = false;
static long     posOpen = DEFAULT_OPEN, posInside = DEFAULT_INSIDE;   // counts from folded
static long     target = 0;
static long     startErr = 0;          // |error| when the move started (runaway check)
static int      dir = 0;               // +1 down, -1 up, 0 stopped
static uint32_t runStart = 0;
static uint32_t faultSince = 0;
static Preferences prefs;

static float amps() { return analogReadMilliVolts(PIN_CS) * 2 / 1100.0f; }   // 1.1 V/A through the 10k/10k divider

static void drive(int d, int pct, uint32_t now) {
  if (d != dir) {                       // (re)starting: reset the stall and fault timers
    runStart = now;
    noInterrupts(); lastEdgeMs = now; interrupts();
    faultSince = 0;
  }
  dir = d;
  digitalWrite(PIN_SLEEP, HIGH);
  digitalWrite(PIN_PH, d > 0 ? DOWN_PH : !DOWN_PH);
  pwm(pct * PWM_TOP / 100);
}

// Remember where we stopped, so a power cycle doesn't lose the position. "valid" is cleared while moving, so a
// power cut mid-move is never restored as a good position.
static void savePosition(bool valid) {
  if (!homed) return;
  prefs.putLong("pos", count());
  prefs.putBool("valid", valid);
}

void motorStop(const char *why) {
  bool wasRunning = mode != M_IDLE;
  pwm(0);
  digitalWrite(PIN_SLEEP, LOW);         // driver asleep; the self-locking screw holds the canopy
  dir = 0;
  mode = M_IDLE;
  if (wasRunning) savePosition(true);
  if (why) { Serial.printf("motor stop: %s\n", why); motorPrintStatus(); }
}

static void fail(const char *why) {     // a safety stop: flag the error so main.cpp can react (abort wind etc.)
  error = true;
  motorStop(why);
}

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
  posOpen   = prefs.getLong("open", DEFAULT_OPEN);
  posInside = prefs.getLong("inside", DEFAULT_INSIDE);
  Serial.printf("motor: open = %ld, inside-out = %ld counts from folded%s\n", posOpen, posInside,
                prefs.isKey("open") ? "" : " (defaults - set them with o / u)");
  if (RESTORE_POSITION && prefs.getBool("valid", false)) {
    setCount(prefs.getLong("pos", 0));
    homed = true;
    Serial.printf("motor: position restored from the last stop (%ld counts). If that's wrong: jog to folded, h\n", count());
  } else {
    Serial.println("motor: position unknown - jog to FOLDED with the arrows, then h");
  }
}

void motorJog(int d, uint32_t now) {
  error = false;
  if (mode == M_IDLE) savePosition(false);
  mode = M_JOGGING;
  drive(d, JOG_PCT, now);
}

void motorSetHere(NamedPos p) {
  if (motorBusy()) motorStop(nullptr);
  if (p == POS_FOLDED) {
    // Folded becomes 0. Open / inside-out are stored relative to folded, so they stay right.
    setCount(0);
    homed = true;
    error = false;
    savePosition(true);
    Serial.println("folded set here (0)");
    return;
  }
  if (!homed) { Serial.println("set folded first: jog to folded, h"); return; }
  long c = count();
  if (p == POS_OPEN) {
    if (c <= 0 || c >= posInside) Serial.println("warning: open should be between folded and inside-out");
    posOpen = c; prefs.putLong("open", c); Serial.printf("open set here (%ld counts), saved\n", c);
  } else {
    if (c <= posOpen) Serial.println("warning: inside-out should be further down than open");
    posInside = c; prefs.putLong("inside", c); Serial.printf("inside-out set here (%ld counts), saved\n", c);
  }
}

static bool goToCounts(long t, uint32_t now) {
  if (!homed) { Serial.println("position unknown - jog to folded with the arrows, then h"); return false; }
  error = false;
  target = constrain(t, 0L, posInside);  // the folded and inside-out positions are the limits
  long e = target - count();
  if (labs(e) <= DEADBAND) { if (mode != M_IDLE) motorStop(nullptr); return true; }   // already there
  if (mode == M_IDLE) savePosition(false);
  startErr = labs(e);
  mode = M_MOVING;
  drive(e > 0 ? +1 : -1, labs(e) > SLOW_ZONE ? MOVE_PCT : SLOW_PCT, now);
  return true;
}

bool motorGoTo(NamedPos p, uint32_t now) {
  return goToCounts(p == POS_FOLDED ? 0 : p == POS_OPEN ? posOpen : posInside, now);
}
bool motorGoToMm(float s, uint32_t now) { return goToCounts(sToCounts(s, STROKE_COUNTS), now); }

void motorUpdate(uint32_t now) {
  if (mode == M_IDLE) return;

  // ---- safety (jogs and moves) ----
  noInterrupts(); uint32_t edge = lastEdgeMs; interrupts();
  bool faultLow = digitalRead(PIN_FAULT) == LOW && now - runStart > FAULT_GRACE;
  if (faultLow && !faultSince) faultSince = now;
  if (!faultLow) faultSince = 0;
  if (faultSince && now - faultSince > FAULT_HOLD_MS)   { fail("driver FAULT (overcurrent / overheating / supply dip)"); return; }
  if (stalled(now, runStart, edge, START_GRACE, STALL_MS)) { fail("stalled - at an end stop, friction, or encoder not counting"); return; }
  if (now - runStart > MAX_RUN_MS)                      { fail("ran too long"); return; }
  if (mode == M_JOGGING) return;        // jogs run until the arrow is released (main.cpp calls motorStop)

  // ---- moves ----
  long e = target - count();
  if (labs(e) > startErr + RUNAWAY) { fail("moving AWAY from the target - swap DOWN_PH, or flip ENC_SIGN"); return; }
  if (labs(e) <= DEADBAND || (e > 0) != (dir > 0)) { motorStop(nullptr); return; }   // arrived, or just went past
  drive(dir, labs(e) <= SLOW_ZONE ? SLOW_PCT : MOVE_PCT, now);                        // slow down near the target
}

bool  motorHomed()    { return homed; }
bool  motorBusy()     { return mode != M_IDLE; }
bool  motorError()    { return error; }
bool  motorAtTarget() { return mode == M_IDLE && !error && labs(target - count()) <= DEADBAND * 3; }
float motorPos()      { return countsToS(count(), STROKE_COUNTS); }

void motorPrintStatus() {
  float s = motorPos();
  Serial.printf("motor: count %ld (~%.1f mm, rib %+.0f deg)  [folded 0, open %ld, inside %ld]  %s%s%s  CS %.2f A\n",
                count(), s, alphaFromS(s), posOpen, posInside,
                mode == M_JOGGING ? (dir > 0 ? "jogging down" : "jogging up") :
                mode == M_MOVING  ? (dir > 0 ? "moving down" : "moving up") : "stopped",
                homed ? "" : "  POSITION UNKNOWN", error ? "  ERROR" : "", amps());
}
