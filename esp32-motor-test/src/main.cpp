// Gizmo umbrella mechanism - FIT0521 + Pololu DRV8874 carrier + ESP32-S3 Thing Plus
// Implements code/mechanism-brief.md: homing, soft limits, trapezoidal position moves,
// named states, wind effect, stall / FAULT handling.
// Builds on Arduino-ESP32 core 2.x and 3.x.
//
// Serial at 115200. Every command is acknowledged; any line ending (or none) works.
//   ?            help                     p            print status
//   h            home (to folded stop)    s            stop (brake + sleep driver)
//   f / o / i    go FOLDED / OPEN / INSIDE_OUT
//   g <mm>       go to nut position s     a <deg>      go to rib angle (-78..+42)
//   v <mm/s>     move speed (0.2-3.0)     w <0-100>    wind effect intensity (0 = off)
//   j+ / j- [pct] [ms]   manual jog test, PH high (+) / low (-), default 20 % for 1000 ms
//
// FIRST-TIME CALIBRATION (brief section 5, all marked VERIFY):
//   1. "j+" and watch the nut. Moves DOWN (umbrella opens)?  DIR_SIGN = +1, else -1.
//   2. Same jog: did the printed count rise as the nut moved down? ENC_SIGN = +1, else -1.
//   3. Mark the screw, jog until it has turned 10 times, read the count -> COUNTS_PER_TURN.
//   4. Then "h" to home, and set AUTO_HOME_ON_BOOT = true.

#include <Arduino.h>
#include <math.h>

// ---------- pins (SparkFun ESP32-S3 Thing Plus; labels on the board = GPIO numbers) ----------
const int PIN_EN    = 5;    // DRV8874 EN/IN1  - PWM (speed)
const int PIN_PH    = 6;    // DRV8874 PH/IN2  - direction
const int PIN_SLEEP = 7;    // DRV8874 SLEEP   - high = driver on
const int PIN_FAULT = 4;    // DRV8874 FAULT   - open drain, low = fault
const int PIN_CS    = 10;   // DRV8874 CS via 10k/10k divider (ADC1)
const int PIN_ENC_A = 1;    // FIT0521 encoder A
const int PIN_ENC_B = 2;    // FIT0521 encoder B

// ---------- calibration (VERIFY on the hardware - see top of file) ----------
const int   DIR_SIGN          = +1;      // +1: PH HIGH moves the nut DOWN (s increasing)
const int   ENC_SIGN          = +1;      // +1: encoder count rises as s increases
const float COUNTS_PER_TURN   = 1496.0f; // x4 quadrature, 11 CPR, 1:34 (DFRobot also quotes 341.2!)
const bool  AUTO_HOME_ON_BOOT = false;   // brief 7.1 - enable once DIR_SIGN is verified
const int   PWM_MIN_PCT       = 12;      // smallest duty that turns the screw under load (VERIFY)

// ---------- mechanism (brief sections 3-4) ----------
const float LEAD_MM      = 2.0f;         // T8, 2 mm lead
const float S_OPEN       = 22.28f;       // ribs horizontal
const float S_MIN        = 0.5f;         // soft limits, 0.5 mm inside each hard stop
const float S_MAX        = 33.7f;
const float S_HARD_MAX   = 34.24f;
const float COUNTS_PER_MM = COUNTS_PER_TURN / LEAD_MM;

const int    N_TAB = 15;
const float  TAB_S[N_TAB] = {0.00, 2.50, 5.00, 7.50, 10.00, 12.50, 15.00, 17.50, 20.00, 22.28,
                             25.00, 27.50, 30.00, 32.50, 34.24};
const float  TAB_A[N_TAB] = {-78.0, -69.5, -60.4, -50.9, -41.6, -32.5, -23.7, -15.3, -7.2, 0.0,
                             8.6, 16.6, 25.0, 34.3, 42.0};

// ---------- motion ----------
const float V_FULL_MM_S = 5.5f;   // nut speed at 100 % PWM (brief 6)
const float V_DEFAULT   = 1.5f;   // default move speed, mm/s (slow - mechanism is attached)
const float V_LIMIT     = 3.0f;   // max settable speed
const float V_CREEP     = 0.3f;   // minimum speed inside the slow zone
const float RAMP_S      = 0.5f;   // trapezoid ramp time
const float SLOW_ZONE   = 2.0f;   // decelerate over the last 2 mm before a soft limit
const float DEADBAND    = 0.1f;   // +-0.1 mm at target
const float KP          = 20.0f;  // % PWM per mm of following error
const int   PWM_MAX_PCT = 60;     // cap during position moves
const int   HOME_PWM    = 30;     // brief 7.1: ~30 % toward folded
const uint32_t HOME_TIMEOUT_MS = 30000;
const uint32_t SETTLE_MS       = 2000;

// ---------- protection ----------
const float    CS_MV_PER_A    = 1100.0f;  // 1.1 V/A
const float    CS_DIVIDER     = 2.0f;
// Hardware limit: 6.8k VREF-GND, 10k pull-up to 3.3 V -> VREF 1.34 V -> ~1.21 A (I = VREF / 1.1 V/A)
const float    STALL_AMPS     = 1.15f;    // just under the ~1.21 A hardware limit
const uint32_t STALL_MS       = 800;
const long     STALL_MIN_CNT  = 4;        // counts that count as "moving"
const int      JOG_MAX_PCT    = 35;
const uint32_t JOG_MAX_MS     = 2000;
const uint32_t FAULT_DEBOUNCE_MS = 20;    // ignore FAULT-low blips from start-up inrush
const uint32_t HOME_GRACE_MS     = 200;   // homing ignores the current limit while starting

// ---------- PWM wrappers: core 3.x uses pin-based LEDC, core 2.x uses channels ----------
const int PWM_FREQ = 20000, PWM_BITS = 10, PWM_TOP = (1 << PWM_BITS) - 1;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwmAttach() { ledcAttach(PIN_EN, PWM_FREQ, PWM_BITS); }
static void pwmWrite(uint32_t duty) { ledcWrite(PIN_EN, duty); }
#else
const int PWM_CH = 0;
static void pwmAttach() { ledcSetup(PWM_CH, PWM_FREQ, PWM_BITS); ledcAttachPin(PIN_EN, PWM_CH); }
static void pwmWrite(uint32_t duty) { ledcWrite(PWM_CH, duty); }
#endif

// ---------- encoder ----------
volatile long encCount = 0;
void IRAM_ATTR onEncA() { encCount += (digitalRead(PIN_ENC_A) == digitalRead(PIN_ENC_B)) ? 1 : -1; }
void IRAM_ATTR onEncB() { encCount += (digitalRead(PIN_ENC_A) != digitalRead(PIN_ENC_B)) ? 1 : -1; }
long readCount() { noInterrupts(); long c = encCount; interrupts(); return c; }

// ---------- state ----------
enum State { UNHOMED, IDLE, HOMING, MOVING, JOG, FAULTED };
const char *STATE_NAME[] = {"UNHOMED", "IDLE", "HOMING", "MOVING", "JOG", "FAULT"};
State state = UNHOMED;
bool  homed = false;
long  homeCount = 0;          // encoder count at s = 0
float vMax = V_DEFAULT;
float ampsF = 0, peakAmps = 0;
int   outPct = 0;             // last commanded duty, signed, + = PH HIGH
bool  awake = false;
uint32_t wakeMs = 0;

float sNow() { return (readCount() - homeCount) * ENC_SIGN / COUNTS_PER_MM; }
void  setS(float s) { homeCount = readCount() - (long)lroundf(s * COUNTS_PER_MM * ENC_SIGN); }

float alphaForS(float s) {
  if (s <= TAB_S[0]) return TAB_A[0];
  for (int k = 1; k < N_TAB; k++)
    if (s <= TAB_S[k]) return TAB_A[k-1] + (TAB_A[k] - TAB_A[k-1]) * (s - TAB_S[k-1]) / (TAB_S[k] - TAB_S[k-1]);
  return TAB_A[N_TAB-1];
}
float sForAlpha(float a) {
  if (a <= TAB_A[0]) return TAB_S[0];
  for (int k = 1; k < N_TAB; k++)
    if (a <= TAB_A[k]) return TAB_S[k-1] + (TAB_S[k] - TAB_S[k-1]) * (a - TAB_A[k-1]) / (TAB_A[k] - TAB_A[k-1]);
  return TAB_S[N_TAB-1];
}

// ---------- driver ----------
void brake() { pwmWrite(0); outPct = 0; }                       // EN low = brake
void driverSleep() { brake(); digitalWrite(PIN_SLEEP, LOW); awake = false; }  // coast; screw self-locks
void driverWake() {
  if (awake) return;
  digitalWrite(PIN_SLEEP, HIGH); awake = true; wakeMs = millis();
  delay(2);                                                       // tWAKE ~1 ms
}
void driveRaw(float pct) {                                        // + = PH HIGH
  pct = constrain(pct, -100.0f, 100.0f);
  if (fabsf(pct) < 0.5f) { brake(); return; }
  driverWake();
  digitalWrite(PIN_PH, pct > 0 ? HIGH : LOW);
  pwmWrite((uint32_t)(fabsf(pct) / 100.0f * PWM_TOP + 0.5f));
  outPct = (int)lroundf(pct);
}
void driveS(float pct) { driveRaw(pct * DIR_SIGN); }              // + = nut down (s increasing)
int  sDirOfOutput() { return outPct == 0 ? 0 : ((outPct > 0) == (DIR_SIGN > 0) ? 1 : -1); }

float motorAmps() { return analogReadMilliVolts(PIN_CS) * CS_DIVIDER / CS_MV_PER_A; }

// ---------- stall detection (>= STALL_AMPS or no encoder movement for >300 ms) ----------
struct { uint32_t lastMoveMs, overSince; long lastCnt; } st;
void stallReset() { st.lastMoveMs = millis(); st.overSince = 0; st.lastCnt = readCount(); }
int stallCheck() {                                                // 0 none, 1 current, 2 no movement
  uint32_t now = millis(); long c = readCount();
  if (labs(c - st.lastCnt) >= STALL_MIN_CNT) { st.lastCnt = c; st.lastMoveMs = now; }
  if (outPct == 0) { st.lastMoveMs = now; st.overSince = 0; return 0; }
  if (ampsF >= STALL_AMPS) { if (!st.overSince) st.overSince = now; else if (now - st.overSince > STALL_MS) return 1; }
  else st.overSince = 0;
  if (now - st.lastMoveMs > STALL_MS) return 2;
  return 0;
}
const char *stallName(int k) { return k == 1 ? "over-current" : "no encoder movement"; }

// ---------- status ----------
void printStatus() {
  long c = readCount();
  if (homed) {
    float s = sNow();
    Serial.printf("%-7s s %6.2f mm  a %+5.1f deg  cnt %7ld  pwm %+4d%%  %.2f A%s\n", STATE_NAME[state], s,
                  alphaForS(s), c, outPct, ampsF, digitalRead(PIN_FAULT) == LOW ? "  FAULT-PIN" : "");
  } else {
    Serial.printf("%-7s s   ?.?? mm (not homed)  cnt %7ld  pwm %+4d%%  %.2f A%s\n", STATE_NAME[state], c,
                  outPct, ampsF, digitalRead(PIN_FAULT) == LOW ? "  FAULT-PIN" : "");
  }
}

int windPct = 0; bool windLeg = false;

void enterFault(const char *why) {
  driverSleep();
  homed = false; windPct = 0;
  state = FAULTED;
  Serial.printf("ERROR: %s - motor disabled, send h to re-home\n", why);
  printStatus();
}

// ---------- moves (trapezoidal profile on s, brief 7.2-7.3) ----------
struct { float target, vmax, p, v; uint32_t settleStart; } mv;

bool startMove(float target, float v) {
  if (state == FAULTED) { Serial.println("refused: FAULT - send h to re-home"); return false; }
  if (!homed)           { Serial.println("refused: position unknown - send h to home first"); return false; }
  target = constrain(target, S_MIN, S_MAX);
  float s = sNow();
  if (fabsf(target - s) < DEADBAND) { Serial.printf("already at s %.2f mm\n", s); return false; }
  mv.target = target; mv.vmax = v; mv.p = s; mv.v = 0; mv.settleStart = 0;
  state = MOVING; stallReset(); peakAmps = 0;
  Serial.printf("move %.2f -> %.2f mm (a %+.1f deg) at %.1f mm/s\n", s, target, alphaForS(target), v);
  return true;
}

void endMove(const char *msg) {
  driverSleep(); state = IDLE;
  float s = sNow();
  Serial.printf("%s: s %.2f mm, a %+.1f deg, peak %.2f A\n", msg, s, alphaForS(s), peakAmps);
}

void tickMove(float dt) {
  float s = sNow();
  float acc = mv.vmax / RAMP_S;
  float dist = mv.target - mv.p;
  float dir = dist >= 0 ? 1.0f : -1.0f;
  float vAllow = fminf(mv.vmax, sqrtf(2.0f * acc * fabsf(dist)));
  float dLim = dir > 0 ? S_MAX - mv.p : mv.p - S_MIN;           // slow zone near soft limits
  vAllow = fminf(vAllow, fmaxf(V_CREEP, mv.vmax * dLim / SLOW_ZONE));
  float vt = dir * vAllow;
  if (fabsf(vt) > fabsf(mv.v)) mv.v += copysignf(fminf(acc * dt, fabsf(vt) - fabsf(mv.v)), vt);
  else mv.v = vt;
  mv.p += mv.v * dt;
  bool refDone = (mv.target - mv.p) * dir <= 0;
  if (refDone) { mv.p = mv.target; mv.v = 0; }

  if (refDone && fabsf(mv.target - s) < DEADBAND) { endMove("arrived"); return; }
  if (refDone) {
    if (!mv.settleStart) mv.settleStart = millis();
    else if (millis() - mv.settleStart > SETTLE_MS) { endMove("could not settle, stopped"); return; }
  }

  float u = mv.v / V_FULL_MM_S * 100.0f + KP * (mv.p - s);
  if (fabsf(u) < 0.5f) u = 0;
  else u = copysignf(PWM_MIN_PCT + fabsf(u), u);                  // friction compensation
  u = constrain(u, (float)-PWM_MAX_PCT, (float)PWM_MAX_PCT);
  if ((s > S_MAX + 0.3f && u > 0) || (s < S_MIN - 0.3f && u < 0)) {
    enterFault("over-travel past soft limit"); return;
  }
  driveS(u);

  int k = stallCheck();
  if (k) {
    if (fabsf(mv.target - s) < 0.5f) endMove("stalled near target, stopped");
    else { char b[64]; snprintf(b, sizeof b, "stall during move (%s)", stallName(k)); enterFault(b); }
  }
}

// ---------- homing (brief 7.1) ----------
uint32_t homeStart;
bool homeFaultHeld = false;
void startHoming() {
  if (digitalRead(PIN_FAULT) == LOW) { Serial.println("refused: DRV8874 FAULT pin is low"); return; }
  windPct = 0; homed = false; state = HOMING; homeStart = millis(); peakAmps = 0;
  stallReset();
  Serial.printf("homing: %d%% toward folded until stall...\n", HOME_PWM);
}
void tickHoming() {
  driveS(-HOME_PWM);
  if (millis() - homeStart > HOME_TIMEOUT_MS) { enterFault("homing timeout - no end stop found"); return; }
  int k = stallCheck();
  if (!k && homeFaultHeld && millis() - homeStart > HOME_GRACE_MS) k = 3;   // current limit reached
  if (k) {
    brake();
    setS(0); homed = true; state = IDLE; homeFaultHeld = false;
    Serial.printf("homing: fold stop found (%s, peak %.2f A), backing off 0.5 mm\n",
                  k == 3 ? "current limit" : stallName(k), peakAmps);
    startMove(S_MIN, 1.0f);
  }
}

// ---------- jog (manual test - bypasses homing, keeps stall/limit protection) ----------
struct { int sign, pct; uint32_t ms, start; long c0; State prev; } jog;
void startJog(int sign, int pct, uint32_t ms) {
  if (state == MOVING || state == HOMING) { Serial.println("refused: busy - send s first"); return; }
  if (digitalRead(PIN_FAULT) == LOW)      { Serial.println("refused: DRV8874 FAULT pin is low"); return; }
  pct = constrain(pct, 1, JOG_MAX_PCT); ms = constrain(ms, (uint32_t)50, JOG_MAX_MS);
  jog = {sign, pct, ms, millis(), readCount(), state};
  windPct = 0; state = JOG; peakAmps = 0; stallReset();
  Serial.printf("jog PH %s at %d%% for %lu ms\n", sign > 0 ? "HIGH" : "LOW", pct, (unsigned long)ms);
}
void endJog(const char *why) {
  driverSleep();
  long d = readCount() - jog.c0;
  Serial.printf("jog %s: %+ld counts = %+.3f screw turns = %+.2f mm nut (if %g counts/turn), peak %.2f A\n",
                why, d, d / COUNTS_PER_TURN, d / COUNTS_PER_MM, COUNTS_PER_TURN, peakAmps);
  state = jog.prev == FAULTED ? FAULTED : (homed ? IDLE : UNHOMED);
  printStatus();
}
void tickJog() {
  uint32_t t = millis() - jog.start;
  if (t >= jog.ms) { endJog("done"); return; }
  float ramp = fminf(1.0f, t / 150.0f);
  driveRaw(jog.sign * jog.pct * ramp);
  if (homed) {
    float s = sNow(); int d = sDirOfOutput();
    if ((d > 0 && s >= S_MAX) || (d < 0 && s <= S_MIN)) { endJog("stopped at soft limit"); return; }
  }
  int k = stallCheck();
  if (k) { char b[48]; snprintf(b, sizeof b, "STOPPED - %s", stallName(k)); endJog(b); }
}

// ---------- commands ----------
void help() {
  Serial.println("h home | f fold | o open | i inside-out | g <mm> | a <deg> | v <mm/s> | w <0-100> wind");
  Serial.println("s stop | p status | j+ / j- [pct] [ms] jog test (default 20% 1000ms, max 35% 2000ms)");
}

void stopAll(const char *why) {
  windPct = 0;
  if (state == JOG) { endJog(why); return; }
  driverSleep();
  if (state == MOVING || state == IDLE) state = IDLE;
  else if (state == HOMING) { homed = false; state = UNHOMED; }
  Serial.printf("%s\n", why); printStatus();
}

void handle(String cmd) {
  cmd.trim();
  if (!cmd.length()) return;
  Serial.printf("> %s\n", cmd.c_str());
  const char *c = cmd.c_str();
  float x; int a1 = 20, a2 = 1000;
  if      (cmd == "?" || cmd == "help") help();
  else if (cmd == "p") printStatus();
  else if (cmd == "s") stopAll("stopped");
  else if (cmd == "h") startHoming();
  else if (cmd == "f") startMove(S_MIN, vMax);
  else if (cmd == "o") startMove(S_OPEN, vMax);
  else if (cmd == "i") startMove(S_MAX, vMax);
  else if (sscanf(c, "g %f", &x) == 1) startMove(x, vMax);
  else if (sscanf(c, "a %f", &x) == 1) startMove(sForAlpha(constrain(x, -78.0f, 42.0f)), vMax);
  else if (sscanf(c, "v %f", &x) == 1) { vMax = constrain(x, 0.2f, V_LIMIT); Serial.printf("speed %.1f mm/s\n", vMax); }
  else if (sscanf(c, "w %f", &x) == 1) {
    windPct = constrain((int)x, 0, 100);
    if (windPct && (!homed || state == FAULTED)) { windPct = 0; Serial.println("refused: home first"); }
    else Serial.printf("wind %d%%\n", windPct);
  }
  else if (c[0] == 'j' && (c[1] == '+' || c[1] == '-')) {
    sscanf(c + 2, "%d %d", &a1, &a2);
    startJog(c[1] == '+' ? 1 : -1, a1, a2);
  }
  else Serial.println("? unknown command - send ? for help");
}

// Non-blocking line reader: ends a line on CR or LF, or after a 400 ms pause
// (so monitors set to "No line ending" also work).
void readSerial() {
  static String buf; static uint32_t lastChar = 0;
  while (Serial.available()) {
    char ch = Serial.read(); lastChar = millis();
    if (ch == '\r' || ch == '\n') { handle(buf); buf = ""; }
    else if (buf.length() < 40) buf += ch;
  }
  if (buf.length() && millis() - lastChar > 400) { handle(buf); buf = ""; }
}

// ---------- main ----------
void setup() {
  pinMode(PIN_SLEEP, OUTPUT); digitalWrite(PIN_SLEEP, LOW);     // brief 7.6: asleep until position known
  pinMode(PIN_PH, OUTPUT);
  pinMode(PIN_FAULT, INPUT_PULLUP);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pwmAttach(); pwmWrite(0);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onEncA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), onEncB, CHANGE);
  analogSetPinAttenuation(PIN_CS, ADC_11db);
  Serial.begin(115200);
  delay(1500);                                                    // let USB CDC enumerate
  Serial.println("\nGizmo umbrella motor - send ? for help");
  if (AUTO_HOME_ON_BOOT) startHoming();
  else Serial.println("UNHOMED (auto-home disabled until DIR_SIGN is verified) - jog with j+/j-, then h");
}

void loop() {
  readSerial();

  static uint32_t lastUs = micros();
  uint32_t nowUs = micros();
  if (nowUs - lastUs < 5000) return;                              // 200 Hz control tick
  float dt = fminf((nowUs - lastUs) / 1e6f, 0.05f);
  lastUs = nowUs;

  ampsF += (motorAmps() - ampsF) * 0.2f;
  if (outPct) peakAmps = fmaxf(peakAmps, ampsF);

  // FAULT pin: the DRV8874 also pulls it low while chopping at the current limit, so
  // debounce out start-up inrush; during homing it means "hit the end stop" (handled there).
  static uint32_t faultSince = 0;
  bool faultLow = awake && millis() - wakeMs > 5 && digitalRead(PIN_FAULT) == LOW;
  if (!faultLow) faultSince = 0;
  else if (!faultSince) faultSince = millis();
  bool faultHeld = faultSince && millis() - faultSince >= FAULT_DEBOUNCE_MS;
  if (state == HOMING) homeFaultHeld = faultHeld;
  else if (faultHeld && state != FAULTED) enterFault("DRV8874 FAULT pin low (over-current / jam)");

  switch (state) {
    case HOMING: tickHoming(); break;
    case MOVING: tickMove(dt); break;
    case JOG:    tickJog();    break;
    case IDLE:
      if (windPct) {                                              // wind: flutter between open and partly inside-out
        float k = windPct / 100.0f;
        float lo = S_OPEN, hi = sForAlpha(fmaxf(3.0f, 42.0f * k));   // >= 3 deg so legs clear the deadband
        windLeg = !windLeg;
        startMove(windLeg ? hi : lo, 0.8f + 2.2f * k);              // if already there, next tick takes the other leg
      }
      break;
    default: break;
  }

  static uint32_t lastPrint = 0;                                  // status only while the motor is active
  if ((state == MOVING || state == HOMING || state == JOG) && millis() - lastPrint >= 250) {
    lastPrint = millis(); printStatus();
  }
}
