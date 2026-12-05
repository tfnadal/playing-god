// Gizmo umbrella - motor. See motor.h.
//
// Control is deliberately simple: full speed towards the target, slow speed for the last SLOW_ZONE_MM, stop inside
// DEADBAND_MM. No PID: the lead screw is self-locking, so once stopped it stays put, and a small overshoot doesn't
// matter for an umbrella. Position comes from the encoder; homing to the folded end stop sets s = 0.
//
// Safety, checked every loop while driving (each prints why it stopped):
//   stall   - no encoder edge for STALL_MS (jammed at an end, or the encoder unplugged)
//   FAULT   - driver FAULT pin held low for FAULT_HOLD_MS (overcurrent, overheating, supply dip)
//   timeout - one move running longer than MAX_RUN_MS
//   runaway - the distance to the target growing instead of shrinking (encoder counting the wrong way)

#include <Arduino.h>
#include "motor.h"
#include "umbrella_logic.h"   // sToCounts, countsToS, alphaFromS, stalled, S_* positions

// ================= SETTINGS =================
static const int PIN_EN = 6, PIN_PH = 7, PIN_SLEEP = 21, PIN_FAULT = 4, PIN_CS = 10, PIN_ENC_A = 1, PIN_ENC_B = 2;
static const int   DOWN_PH       = HIGH;    // PH level that moves the nut DOWN (opens). Swap if "j 2" goes up
static const long  STROKE_COUNTS = 30000;   // encoder counts folded -> inside-out (measured 32,551; 30,000 chosen)
static const float SOFT_MM       = 0.5;     // soft limits this far inside each end stop (the linkage jams past the ends)

static const int   MOVE_PCT      = 70;      // PWM % for normal moves
static const int   SLOW_PCT      = 40;      // PWM % near the target and for jogging. Raise if it won't start
static const int   HOME_PCT      = 60;      // PWM % for homing (40 % could fail to start from inside-out under load)
static const uint32_t BACKOFF_MS = 1500;    // homing: if it barely moved, drive down this long, then try up again
static const long  MIN_HOME_MOVE = 500;     // homing must travel at least this many counts to trust the result
static const float SLOW_ZONE_MM  = 1.5;     // switch to SLOW_PCT this close to the target
static const float DEADBAND_MM   = 0.1;     // "arrived" inside this

static const uint32_t STALL_MS      = 300;    // no encoder edge this long while driving = stalled
static const uint32_t START_GRACE   = 250;    // ...ignored for this long after starting, so the motor can spin up
static const uint32_t FAULT_GRACE   = 5;      // ignore FAULT this long after waking the driver (~1 ms wake-up)
static const uint32_t FAULT_HOLD_MS = 20;     // FAULT must stay low this long (short blips = PWM noise, ignored)
static const uint32_t MAX_RUN_MS    = 20000;  // no single move should take this long
static const long     RUNAWAY       = 2000;   // counts the error may grow by before we decide it's going the wrong way

// ================= ENCODER =================
// Interrupt on every edge of A and B = 4 counts per pulse. encSign flips the count if homing finds it backwards.
// Starts at -1: in the Phase 0 test the raw count went UP (+32,551) while the nut went up, and we want s (down) positive.
static volatile long     enc = 0;
static volatile uint32_t lastEdgeMs = 0;
static int encSign = -1;
static void IRAM_ATTR onA() { enc += (digitalRead(PIN_ENC_A) == digitalRead(PIN_ENC_B)) ? 1 : -1; lastEdgeMs = millis(); }
static void IRAM_ATTR onB() { enc += (digitalRead(PIN_ENC_A) != digitalRead(PIN_ENC_B)) ? 1 : -1; lastEdgeMs = millis(); }
static long count() { noInterrupts(); long c = enc; interrupts(); return c * encSign; }
static void setCount(long c) { noInterrupts(); enc = c * encSign; interrupts(); }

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
enum Mode { M_IDLE, M_HOMING, M_MOVING };
static Mode     mode = M_IDLE;
static bool     homed = false;
static bool     error = false;
static bool     limits = true;         // false for jogs
static long     target = 0;
static long     startErr = 0;          // |error| when the move started (runaway check)
static long     homeStart = 0;         // count when this homing try started (direction check)
static int      homeStep = 0;          // 0 first try up, 1 backing off down, 2 second try up
static int      dir = 0;               // +1 down, -1 up, 0 stopped
static uint32_t runStart = 0;
static uint32_t faultSince = 0;

static long mmToCounts(float mm) { return sToCounts(mm, STROKE_COUNTS); }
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

void motorStop(const char *why) {
  pwm(0);
  digitalWrite(PIN_SLEEP, LOW);         // driver asleep; the self-locking screw holds the canopy
  dir = 0;
  mode = M_IDLE;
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
}

void motorHome(uint32_t now) {
  error = false;
  homed = false;
  homeStart = count();
  homeStep = 0;
  mode = M_HOMING;
  Serial.println("homing: driving UP to the folded end stop... (the nut should rise, ribs folding down)");
  drive(-1, HOME_PCT, now);
}

bool motorGoTo(float s, uint32_t now) {
  if (!homed) { Serial.println("not homed - send h first (or use j to jog)"); return false; }
  error = false;
  s = constrain(s, S_FOLDED + SOFT_MM, S_INSIDE_OUT - SOFT_MM);
  target = mmToCounts(s);
  limits = true;
  long e = target - count();
  if (labs(e) <= mmToCounts(DEADBAND_MM)) { motorStop(nullptr); return true; }   // already there
  startErr = labs(e);
  mode = M_MOVING;
  drive(e > 0 ? +1 : -1, labs(e) > mmToCounts(SLOW_ZONE_MM) ? MOVE_PCT : SLOW_PCT, now);
  return true;
}

void motorJog(float mm, uint32_t now) {
  error = false;
  target = count() + mmToCounts(mm);
  limits = false;
  startErr = labs(target - count());
  if (startErr == 0) return;
  mode = M_MOVING;
  drive(mm > 0 ? +1 : -1, SLOW_PCT, now);
}

void motorUpdate(uint32_t now) {
  if (mode == M_IDLE) return;

  // ---- safety ----
  noInterrupts(); uint32_t edge = lastEdgeMs; interrupts();
  bool faultLow = digitalRead(PIN_FAULT) == LOW && now - runStart > FAULT_GRACE;
  if (faultLow && !faultSince) faultSince = now;
  if (!faultLow) faultSince = 0;
  bool isStalled = stalled(now, runStart, edge, START_GRACE, STALL_MS);

  if (mode == M_HOMING) {
    bool atEnd = isStalled || (faultSince && now - faultSince > FAULT_HOLD_MS);
    if (homeStep == 1) {                       // backing off down for a moment, then try up again
      if (atEnd || now - runStart > BACKOFF_MS) {
        motorStop(nullptr);
        mode = M_HOMING; homeStep = 2; homeStart = count();
        Serial.println("homing: trying UP again");
        drive(-1, HOME_PCT, now);
      }
      return;
    }
    if (atEnd) {
      // At the folded end the screw jams: a stall (or the driver's overcurrent FAULT) is how we find s = 0.
      long moved = count() - homeStart;
      motorStop(nullptr);
      if (labs(moved) < MIN_HOME_MOVE) {
        // Barely moved: either already folded, or it couldn't start. Never trust that as "folded" -
        // back off down a little and try once more, so the second try always has some travel to measure.
        if (homeStep == 0) {
          Serial.printf("homing: hardly moved (%ld counts) - backing off down and trying again\n", moved);
          mode = M_HOMING; homeStep = 1;
          drive(+1, HOME_PCT, now);
          return;
        }
        fail("homing: the motor won't travel UP. If the nut moved DOWN instead, swap DOWN_PH at the top of motor.cpp");
        return;
      }
      // Going up should make the count go DOWN. If it went up, the encoder counts the other way here: flip it.
      if (moved > 0) { encSign = -encSign; Serial.printf("homing: encoder counted the wrong way - flipped it (now %d)\n", encSign); }
      setCount(0);
      homed = true;
      Serial.printf("homing: done after %ld counts up. Folded = 0 mm. Backing off to the soft limit.\n", labs(moved));
      motorGoTo(S_FOLDED + SOFT_MM, now);
    } else if (now - runStart > MAX_RUN_MS) fail("homing took too long - is the motor turning? (try j -2)");
    return;
  }

  // ---- M_MOVING ----
  long e = target - count();
  if (faultSince && now - faultSince > FAULT_HOLD_MS) { fail("driver FAULT (overcurrent / overheating / supply dip)"); return; }
  if (isStalled)                       { fail("stalled - jammed, or encoder not counting"); return; }
  if (now - runStart > MAX_RUN_MS)     { fail("move took too long"); return; }
  if (labs(e) > startErr + RUNAWAY)    { fail("moving AWAY from the target - swap DOWN_PH, or the encoder sign"); return; }
  if (labs(e) <= mmToCounts(DEADBAND_MM) || (e > 0) != (dir > 0)) {   // arrived, or just went past it
    motorStop(nullptr);
    return;
  }
  if (limits) {                        // belt and braces: never drive past a soft limit, whatever the target
    long pos = count();
    if ((dir > 0 && pos > mmToCounts(S_INSIDE_OUT - SOFT_MM)) ||
        (dir < 0 && pos < mmToCounts(S_FOLDED + SOFT_MM))) { fail("hit a soft limit"); return; }
  }
  // slow down near the target (jogs are always slow)
  int pct = (!limits || labs(e) <= mmToCounts(SLOW_ZONE_MM)) ? SLOW_PCT : MOVE_PCT;
  drive(dir, pct, now);
}

bool  motorHomed()    { return homed; }
bool  motorBusy()     { return mode != M_IDLE; }
bool  motorError()    { return error; }
bool  motorAtTarget() { return mode == M_IDLE && !error && labs(target - count()) <= mmToCounts(DEADBAND_MM) * 3; }
float motorPos()      { return countsToS(count(), STROKE_COUNTS); }

void motorPrintStatus() {
  float s = motorPos();
  Serial.printf("motor: s %.2f mm (rib %+.0f deg)  count %ld  %s%s%s  CS %.2f A\n",
                s, alphaFromS(s), count(),
                mode == M_HOMING ? "HOMING" : mode == M_MOVING ? (dir > 0 ? "moving down" : "moving up") : "stopped",
                homed ? "" : "  NOT HOMED", error ? "  ERROR" : "", amps());
}
