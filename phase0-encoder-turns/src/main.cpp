// Gizmo - PHASE 0: how many encoder counts is one turn of the motor output shaft (= one turn of the lead screw)?
//
// Wiring = perfboard v2 (same as esp32-gizmo-test): EN 6, PH 7, SLEEP 21, FAULT 4, CS 10, encoder A 1 / B 2.
//
// HOW TO MEASURE (about 5 minutes)
//   1. Stick a small tape flag on the lead screw (or coupler) so you can see when it has done a full turn,
//      and pick a fixed reference next to it (a frame edge, a pen mark).
//   2. Start at one end stop. The screw is Tr8x8 = 8 mm LEAD, so the whole stroke is only ~3-4 turns: measure 1 or 2
//      exact turns (not 10). Measuring from end stop to end stop also gives the full stroke in counts directly.
//   3. Type  slow  + Enter, then tap DOWN until the flag lines up with the reference. Type  z  (count = 0).
//      Always finish on the mark going DOWN, at both ends: the gearbox has some backlash and approaching from the
//      same side cancels it out.
//   4. Hold the arrow and count passes of the flag. Stop just before the last one, then tap onto the mark.
//   5. Type  t 2  (for 2 turns) -> prints counts per turn.  (Optional) measure the nut travel with calipers and type
//      mm 16.0  -> prints counts per mm and the implied screw lead (should come out at ~8 mm).
//   6. Check it: line up the mark, type  go 1  -> drives exactly one turn by the measured value. The flag should come
//      back to the mark. go 5 for five turns, etc.
//   Write the counts/turn into the umbrella firmware as ENC_COUNTS_PER_TURN.
//   Motor: 1:262 gearbox. Rough guess if it has the common 11-pulse encoder: 11 x 4 x 262 = ~11,500 counts per turn.
//   First measurement (5 Dec): end stop to end stop = 32,551 counts in about 3 turns = ~10,850 per turn.
//
// Safety: it stops by itself if the encoder doesn't move for STALL_MS while driving (jam or wiring fault),
// if the driver pulls FAULT low, or after MAX_RUN_MS (2 min).

#include <Arduino.h>

// ================= SETTINGS =================
const int PIN_EN = 6, PIN_PH = 7, PIN_SLEEP = 21, PIN_FAULT = 4, PIN_CS = 10, PIN_ENC_A = 1, PIN_ENC_B = 2;
const int      FAST_PCT    = 60;      // PWM duty while jogging normally (same as esp32-gizmo-test)
const int      SLOW_PCT    = 30;      // "slow" mode, for creeping onto the mark. Raise it if the motor won't start
const int      DOWN_PH     = HIGH;    // PH level that moves the nut down (opens) - swap if backwards
const int      ENC_SIGN    = 1;       // set to -1 if the count goes DOWN while the nut moves down
const uint32_t STALL_MS    = 300;     // no encoder change for this long while driving = jammed -> stop
const uint32_t START_GRACE = 250;     // ...but give the motor this long to start moving first
const uint32_t MAX_RUN_MS  = 120000;  // safety: stop any run longer than this. Long because the 1:262 gearbox is slow:
                                      // a long run can take over 30 s. Note the time per turn - it sets the wind timings
const long     GO_DEADBAND = 5;       // "go": stop within this many counts of the target
const uint32_t FAULT_GRACE_MS = 5;    // ignore FAULT this long after waking the driver (it needs ~1 ms to start up)
const uint32_t FAULT_HOLD_MS  = 20;   // FAULT must stay low this long to count. Shorter blips (PWM noise on the weak
                                      // internal pull-up, or a supply dip at motor start) are printed but don't stop it

// ================= PWM (core 2.x and 3.x) =================
const int PWM_TOP = 1023;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmSetup() { ledcAttach(PIN_EN, 20000, 10); }
void pwm(int d) { ledcWrite(PIN_EN, d); }
#else
void pwmSetup() { ledcSetup(0, 20000, 10); ledcAttachPin(PIN_EN, 0); }
void pwm(int d) { ledcWrite(0, d); }
#endif

// ================= ENCODER =================
// Interrupt on every edge of A and B = 4 counts per encoder pulse (full quadrature resolution).
volatile long enc = 0;
volatile uint32_t lastEdgeMs = 0;
void IRAM_ATTR onA() { enc += (digitalRead(PIN_ENC_A) == digitalRead(PIN_ENC_B)) ? 1 : -1; lastEdgeMs = millis(); }
void IRAM_ATTR onB() { enc += (digitalRead(PIN_ENC_A) != digitalRead(PIN_ENC_B)) ? 1 : -1; lastEdgeMs = millis(); }
long count() { noInterrupts(); long c = enc; interrupts(); return c * ENC_SIGN; }

// ================= MOTOR =================
int dir = 0;                // +1 down, -1 up, 0 stopped
bool slow = false;
bool toTarget = false;
long target = 0;
uint32_t runStart = 0;
long countsPerTurn = 0;     // set by "t N"; used by "go N"

float amps() { return analogReadMilliVolts(PIN_CS) * 2 / 1100.0; }   // 1.1 V/A through the 10k/10k divider

void printPos() {
  long c = count();
  Serial.printf("count %7ld", c);
  if (countsPerTurn) Serial.printf("  = %.2f turns", (float)c / countsPerTurn);
  Serial.printf("  CS %.2f A%s\n", amps(), dir > 0 ? "  (down)" : dir < 0 ? "  (up)" : "");
}

void run(int d) {
  dir = d; runStart = millis();
  noInterrupts(); lastEdgeMs = millis(); interrupts();   // start the stall timer from now
  digitalWrite(PIN_SLEEP, HIGH);
  digitalWrite(PIN_PH, d > 0 ? DOWN_PH : !DOWN_PH);
  pwm((slow ? SLOW_PCT : FAST_PCT) * PWM_TOP / 100);
}

void stopMotor() {
  pwm(0); digitalWrite(PIN_SLEEP, LOW);   // lead screw is self-locking, so sleeping the driver still holds position
  dir = 0; toTarget = false;
  printPos();
}

// Called every loop while running. Each check has its own message so you know WHY it stopped.
void safetyChecks() {
  if (!dir) return;
  uint32_t now = millis();
  noInterrupts(); uint32_t edge = lastEdgeMs; interrupts();
  // FAULT: debounced. Print every blip with its timing so the cause can be worked out (see the "f" command).
  static uint32_t faultSince = 0;
  bool faultLow = digitalRead(PIN_FAULT) == LOW && now - runStart > FAULT_GRACE_MS;
  if (faultLow && !faultSince) { faultSince = now; Serial.printf("FAULT went low %lu ms after start (CS %.2f A)\n", now - runStart, amps()); }
  if (!faultLow && faultSince) { Serial.printf("FAULT blip, lasted %lu ms - ignored\n", now - faultSince); faultSince = 0; }
  if (faultSince && now - faultSince > FAULT_HOLD_MS) {
    Serial.println("STOP: driver FAULT held low - real fault: supply dip below ~4.5 V (undervoltage), overcurrent or overheating");
    faultSince = 0; stopMotor();
  }
  else if (now - runStart > START_GRACE && now - edge > STALL_MS) {
    Serial.println("STOP: no encoder movement - jammed at an end, or encoder not wired (check yellow/green/blue/black)");
    stopMotor();
  }
  else if (now - runStart > MAX_RUN_MS)                       { Serial.println("STOP: run too long"); stopMotor(); }
}

// ================= INPUT =================
// Holding an arrow key: the terminal repeats it about every 30-50 ms after a ~500 ms delay, so "held" = a repeat
// arrived recently. The longer first timeout covers the gap before auto-repeat starts.
int keyDir = 0; uint32_t lastKeyMs = 0; bool repeating = false;
bool keyHeld() { return keyDir && millis() - lastKeyMs < (repeating ? 150 : 650); }
void onArrow(int d) {
  uint32_t now = millis();
  toTarget = false;
  if (d == keyDir && now - lastKeyMs < 650) repeating = true;
  else { repeating = false; if (dir) stopMotor(); run(d); }
  keyDir = d; lastKeyMs = now;
}

// "f": read FAULT with the motor NOT driving, asleep and awake. Separates a wiring problem from a running problem.
void faultCheck() {
  if (dir) stopMotor();
  int asleep = digitalRead(PIN_FAULT);
  digitalWrite(PIN_SLEEP, HIGH); delay(10);        // awake, but EN = 0 so the motor doesn't move
  int awake = digitalRead(PIN_FAULT);
  digitalWrite(PIN_SLEEP, LOW);
  Serial.printf("FAULT pin (GPIO%d): asleep %s, awake %s\n", PIN_FAULT, asleep ? "HIGH" : "LOW", awake ? "HIGH" : "LOW");
  if (!asleep || !awake) Serial.println("  LOW with the motor stopped = wiring: check I-B -> L-O really goes to GPIO4, and no bridge to a GND hole");
  else                   Serial.println("  both HIGH = wiring is fine. If it still stops while running, it's the supply dipping or real overcurrent");
}

void help() {
  Serial.println("hold UP/DOWN arrow = run | slow = toggle slow speed | s = stop | z = zero here | p = print");
  Serial.println("t N  = I did N turns -> counts per turn   | mm X = nut moved X mm -> counts per mm + lead");
  Serial.println("go N = drive N turns down (negative = up) using the measured counts per turn");
  Serial.println("f    = check the FAULT pin with the motor stopped (wiring test)");
}

void command(String s) {
  s.trim();
  if (s == "") return;
  if (s == "s") stopMotor();
  else if (s == "p") printPos();
  else if (s == "f") faultCheck();
  else if (s == "z") { noInterrupts(); enc = 0; interrupts(); Serial.println("count = 0 (line the flag up with the mark first)"); }
  else if (s == "slow") { slow = !slow; Serial.printf("speed: %s (%d %%)\n", slow ? "slow" : "fast", slow ? SLOW_PCT : FAST_PCT); }
  else if (s.startsWith("t ")) {
    float turns = s.substring(2).toFloat();
    long c = count();
    if (turns <= 0) { Serial.println("usage: t 2  (number of turns since z)"); return; }
    countsPerTurn = lround(labs(c) / turns);
    Serial.printf("RESULT: %ld counts over %.2f turns = %ld counts per output turn\n", labs(c), turns, countsPerTurn);
    if (c < 0) Serial.println("  note: count went negative going down -> set ENC_SIGN = -1 in the umbrella code");
  }
  else if (s.startsWith("mm ")) {
    float mm = s.substring(3).toFloat();
    long c = labs(count());
    if (mm <= 0 || c == 0) { Serial.println("usage: mm 16.0  (nut travel since z)"); return; }
    Serial.printf("RESULT: %.1f counts per mm of nut travel\n", c / mm);
    if (countsPerTurn) Serial.printf("  lead = %.2f mm per turn\n", mm * countsPerTurn / c);
  }
  else if (s.startsWith("go ")) {
    if (!countsPerTurn) { Serial.println("measure first: t N"); return; }
    float turns = s.substring(3).toFloat();
    target = count() + lround(turns * countsPerTurn);
    if (labs(target - count()) <= GO_DEADBAND) return;
    keyDir = 0; toTarget = true; run(target > count() ? +1 : -1);
    Serial.printf("going %.2f turns -> count %ld\n", turns, target);
  }
  else help();
}

void readSerial() {             // arrow keys arrive as ESC [ A (up) / ESC [ B (down)
  static int esc = 0; static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (esc == 0 && c == 27) esc = 1;
    else if (esc == 1 && c == '[') esc = 2;
    else if (esc == 2) { esc = 0; if (c == 'A') onArrow(-1); if (c == 'B') onArrow(+1); }
    else {
      esc = 0;
      if (c == '\n' || c == '\r') { if (line.length()) Serial.println(); command(line); line = ""; }
      else if (c == 8 || c == 127) { if (line.length()) { line.remove(line.length() - 1); Serial.print("\b \b"); } }
      else if (isPrintable(c)) { line += c; Serial.print(c); }
    }
  }
}

// ================= MAIN =================
void setup() {
  pinMode(PIN_SLEEP, OUTPUT); digitalWrite(PIN_SLEEP, LOW);
  pinMode(PIN_PH, OUTPUT);
  pinMode(PIN_FAULT, INPUT_PULLUP);
  pinMode(PIN_ENC_A, INPUT_PULLUP); pinMode(PIN_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), onB, CHANGE);
  pwmSetup(); pwm(0);
  Serial.begin(115200);
  delay(1500);                  // give USB serial time to connect
  Serial.println("\nGizmo PHASE 0 - encoder counts per output turn. Steps are at the top of main.cpp.");
  help();
}

void loop() {
  readSerial();
  if (keyDir && !keyHeld()) { keyDir = 0; if (dir) stopMotor(); }          // arrow released
  if (toTarget) {                                                         // "go": stop at target (or if we overshoot)
    long e = target - count();
    if (labs(e) <= GO_DEADBAND || (e > 0) != (dir > 0)) stopMotor();
  }
  safetyChecks();
  static uint32_t lastPrint = 0;
  if (dir && millis() - lastPrint > 250) { lastPrint = millis(); printPos(); }
}
