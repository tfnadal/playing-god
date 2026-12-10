// Gizmo umbrella - motor. See motor.h.
//
// Control is deliberately simple: full speed towards the target, slow speed for the last SLOW_ZONE counts, stop
// inside DEADBAND. No PID: the lead screw is self-locking, so once stopped it stays put, and a small overshoot
// doesn't matter for an umbrella. Everything is in encoder counts, measured from folded (0).
//
// Safety, checked every loop while driving (each prints why it stopped). There is NO software stall check: gaps in
// the encoder signal made it trip constantly (5 Dec). At an end stop the driver's own current limit protects the
// motor; releasing the arrow (or the timeout) stops it.
//   FAULT   - driver FAULT pin held low for FAULT_HOLD_MS. Short FAULT pulses are normal: the DRV8874 also pulls
//             FAULT low while it chops at its current limit, so only a long one counts as a real fault
//   timeout - one move running longer than MAX_RUN_MS
//   runaway - the distance to the target growing instead of shrinking (direction or encoder sign wrong)

#include <Arduino.h>
#include <Preferences.h>
#include <ESP32Encoder.h>
#include "motor.h"
#include "umbrella_logic.h"   // sToCounts, countsToS, alphaFromS

// ================= SETTINGS =================
static const int PIN_EN = 6, PIN_PH = 7, PIN_SLEEP = 21, PIN_FAULT = 4, PIN_CS = 10, PIN_ENC_A = 1, PIN_ENC_B = 2;
static const int   DOWN_PH       = HIGH;    // PH level that moves the nut DOWN (opens). Swap if DOWN arrow goes up
static const int   ENC_SIGN      = -1;      // +1 or -1 so the count goes UP as the nut goes DOWN. Phase 0 test: raw
                                            // count rose going up, hence -1. If "p" shows it falling on DOWN, flip it
static const long  STROKE_COUNTS = 30000;   // folded -> inside-out, only used for mm <-> counts in "g 15" and printing
static const long  DEFAULT_OPEN   = 19521;  // used until you set "o" (= 22.28 mm of 34.24 mm x 30000)
static const long  DEFAULT_INSIDE = 29562;  // used until you set "u" (0.5 mm inside the measured end)

// Power depends on the SUPPLY: on the power bank the highest duty that ran fell to 60 % (it couldn't deliver the
// current, even fully charged); on a 5 V wall adapter 100 % is smooth (6 Dec). Use mains, or drop these to 60 %.
// Instant starts trip the driver; every start here ramps up over RAMP_MS.
static const int   JOG_PCT       = 60;      // PWM % while holding an arrow (slower = easier to stop on a position)
static const int   MOVE_PCT      = 100;     // PWM % for normal moves (100 % smooth on the wall supply with the 300 ms ramp, 6 Dec)
static const int   SLOW_PCT      = 60;      // PWM % for the last SLOW_ZONE counts, so it doesn't slam into open / the stops
static const uint32_t RAMP_MS    = 300;     // soft start: 0 -> full duty over this long. 300 ms makes 100 % work; instant starts trip the driver
static const long  SLOW_ZONE     = 2600;    // ~3 mm: arrive gently, so a 100 % move can't slam into an end stop and wedge
static const long  DEADBAND      = 90;      // ~0.1 mm: "arrived"
// Getting stuck: if the count moves less than PROGRESS_COUNTS in PROGRESS_MS during a move...
static const long     PROGRESS_COUNTS = 50;
static const uint32_t PROGRESS_MS     = 500;
static const long     NEAR_TARGET     = 2600;  // ...within ~3 mm of the target: call it arrived (it's at an end stop -
                                               //    positions set by jogging into the stop can't always be re-reached)
static const int      BOOST_PCT       = 100;  // ...further away: keep going at full power

// FAULT is only LOGGED, never stops the motor - exactly like motor-jog-100. The DRV8874 pulls FAULT low while it
// limits current under load, so stopping on it killed moves the jog test runs straight through. The driver protects
// itself; the run timeout and the end-stop logic stop the motor.
static const bool     STOP_ON_FAULT = false;
static const uint32_t FAULT_GRACE   = 5;      // ignore FAULT this long after waking the driver (~1 ms wake-up)
static const uint32_t FAULT_HOLD_MS = 1000;   // (only if STOP_ON_FAULT) FAULT low this long = real fault
static const uint32_t MAX_RUN_MS    = 20000;  // no single move should take this long
static const long     RUNAWAY       = 2000;   // counts the error may grow by before we decide it's going the wrong way
static const bool     RESTORE_POSITION = true;   // after a power cycle, carry on from the last clean stop

// ================= ENCODER =================
// Counted by the ESP32-S3's hardware pulse counter (PCNT), not by interrupts. The interrupt decoder lost and
// mis-signed counts whenever Wi-Fi / the LED output delayed it (6 Dec: count -8227 at "folded + 9 mm", open saved at
// 1476 of ~30000) - so moves overran into the end stops and looked like stalls. PCNT counts in hardware with a
// glitch filter, whatever else the processor is doing. Full quadrature = 4 counts per pulse, same scale as before.
static ESP32Encoder encoder;
static const uint16_t ENC_FILTER = 1023;    // glitch filter in 12.5 ns ticks (1023 = ~12.8 us): ignores PWM noise spikes
static long count() { return (long)encoder.getCount() * ENC_SIGN; }
static void setCount(long c) { encoder.setCount((int64_t)c * ENC_SIGN); }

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
static bool     arrived = false;       // the last move finished properly (at the target, or at an end stop near it)
static bool     boosted = false;       // this move got stuck once and now runs at BOOST_PCT
static bool     gentle = false;        // this move runs at JOG_PCT all the way (recovery moves)
static uint32_t rampStart = 0;         // when the current run started (soft start)
static uint32_t faultLowCount = 0;     // loops with FAULT low in this run (printed in the status, like the jog test)
static long     progressCount = 0;     // count and time of the last real progress during a move
static uint32_t progressMs = 0;
static int      dir = 0;               // +1 down, -1 up, 0 stopped
static uint32_t runStart = 0;
static uint32_t faultSince = 0;
static Preferences prefs;

static float amps() { return analogReadMilliVolts(PIN_CS) * 2 / 1100.0f; }   // 1.1 V/A through the 10k/10k divider

static void drive(int d, int pct, uint32_t now) {
  if (d != dir) {                       // (re)starting: reset the timeout and fault timers
    runStart = now;
    rampStart = now;
    faultSince = 0;
    faultLowCount = 0;
  }
  dir = d;
  digitalWrite(PIN_SLEEP, HIGH);
  digitalWrite(PIN_PH, d > 0 ? DOWN_PH : !DOWN_PH);
  // Soft start: ramp from 0 to pct over RAMP_MS. drive() is called every loop, so the ramp runs by itself.
  float ramp = now - rampStart < RAMP_MS ? (float)(now - rampStart) / RAMP_MS : 1.0f;
  pwm((int)(pct * ramp * PWM_TOP / 100));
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
  ESP32Encoder::useInternalWeakPullResistors = puType::up;   // same pull-ups as INPUT_PULLUP before
  encoder.attachFullQuad(PIN_ENC_A, PIN_ENC_B);
  encoder.setFilter(ENC_FILTER);
  encoder.setCount(0);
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
  arrived = false;                      // a jog never counts as reaching a move's target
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

static bool goToCounts(long t, uint32_t now, bool gentleMove) {
  if (!homed) { Serial.println("position unknown - jog to folded with the arrows, then h"); return false; }
  error = false;
  target = constrain(t, 0L, posInside);  // the folded and inside-out positions are the limits
  long e = target - count();
  if (labs(e) <= DEADBAND) { if (mode != M_IDLE) motorStop(nullptr); arrived = true; return true; }   // already there
  if (mode == M_IDLE) savePosition(false);
  startErr = labs(e);
  arrived = false; boosted = false; gentle = gentleMove;
  progressCount = count(); progressMs = now;
  mode = M_MOVING;
  drive(e > 0 ? +1 : -1, gentle ? JOG_PCT : labs(e) > SLOW_ZONE ? MOVE_PCT : SLOW_PCT, now);
  return true;
}

bool motorGoTo(NamedPos p, uint32_t now, bool gentleMove) {
  return goToCounts(p == POS_FOLDED ? 0 : p == POS_OPEN ? posOpen : posInside, now, gentleMove);
}
bool motorGoToMm(float s, uint32_t now) { return goToCounts(sToCounts(s, STROKE_COUNTS), now, false); }

void motorUpdate(uint32_t now) {
  if (mode == M_IDLE) return;

  // ---- safety (jogs and moves) ----
  bool faultLow = digitalRead(PIN_FAULT) == LOW && now - runStart > FAULT_GRACE;
  if (faultLow && !faultSince) faultSince = now;
  if (!faultLow) faultSince = 0;
  if (faultLow) faultLowCount++;
  if (STOP_ON_FAULT && faultSince && now - faultSince > FAULT_HOLD_MS) { fail("driver FAULT (overcurrent / overheating / supply dip)"); return; }
  if (now - runStart > MAX_RUN_MS) {
    Serial.printf("motor: stuck at count %ld, target %ld\n", count(), target);
    fail("ran too long"); return;
  }
  if (mode == M_JOGGING) { drive(dir, JOG_PCT, now); return; }   // keeps the soft-start ramp going; runs until released

  // ---- moves ----
  long e = target - count();
  if (labs(e) > startErr + RUNAWAY) { fail("moving AWAY from the target - swap DOWN_PH, or flip ENC_SIGN"); return; }
  if (labs(e) <= DEADBAND || (e > 0) != (dir > 0)) { motorStop(nullptr); arrived = true; return; }   // arrived, or just went past

  // Progress check (NOT a stall stop - it never gives up, so encoder hiccups can't cause false errors):
  long c = count();
  if (labs(c - progressCount) >= PROGRESS_COUNTS) { progressCount = c; progressMs = now; }
  else if (now - progressMs > PROGRESS_MS) {
    if (labs(e) <= NEAR_TARGET) {                   // stuck right next to the target = at the end stop: done
      Serial.printf("motor: stopped %ld counts short of the target (end stop) - counts as arrived\n", labs(e));
      // At folded or inside-out the stop IS the position, so trust it over the count: this undoes counts the
      // encoder lost along the way, every time an end is reached. (Not for open: that's mid-stroke, no stop.)
      if (target == 0 || target == posInside) {
        Serial.printf("motor: re-synced the count to the %s end (%ld -> %ld)\n", target == 0 ? "folded" : "inside-out", c, target);
        setCount(target);
      }
      motorStop(nullptr); arrived = true; return;
    }
    if (!boosted) { boosted = true; Serial.printf("motor: struggling at count %ld - boosting to %d %%\n", c, BOOST_PCT); }
    progressMs = now;                               // give the boost time to work before checking again
  }
  int pct = gentle ? JOG_PCT : boosted ? BOOST_PCT : labs(e) <= SLOW_ZONE ? SLOW_PCT : MOVE_PCT;   // slow down near the target
  drive(dir, pct, now);
}

bool  motorHomed()    { return homed; }
bool  motorBusy()     { return mode != M_IDLE; }
bool  motorError()    { return error; }
bool  motorAtTarget() { return mode == M_IDLE && !error && arrived; }   // includes "stopped at the end stop near it"
float motorPos()      { return countsToS(count(), STROKE_COUNTS); }

void motorPrintStatus() {
  float s = motorPos();
  Serial.printf("motor: count %ld (~%.1f mm, rib %+.0f deg)  [folded 0, open %ld, inside %ld]  %s%s%s  CS %.2f A  FAULT %s (low %lu loops this run)\n",
                count(), s, alphaFromS(s), posOpen, posInside,
                mode == M_JOGGING ? (dir > 0 ? "jogging down" : "jogging up") :
                mode == M_MOVING  ? (dir > 0 ? "moving down" : "moving up") : "stopped",
                homed ? "" : "  POSITION UNKNOWN", error ? "  ERROR" : "", amps(), digitalRead(PIN_FAULT) ? "ok" : "LOW", (unsigned long)faultLowCount);
}
