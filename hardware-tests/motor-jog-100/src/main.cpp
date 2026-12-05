// Gizmo - motor jog at 100 % PWM to check whether the stalling is MECHANICAL.
//
// No stall check, no timeout, no limits: only you. Hold UP / DOWN arrow to run, let go to stop.
// Careful at the ends - there's nothing to stop it pushing into the end stops except letting go
// (the DRV8874's own current limit protects the motor meanwhile).
//
// While running it prints every 200 ms:  count, speed (counts/s), motor current, FAULT pin.
// What to look for:
//   - speed steady all the way         -> mechanism is fine, the problem was PWM / software
//   - speed drops / current rises at the same place every time -> MECHANICAL: binding at that position
//     (rib catching, nut adapter rubbing, fabric pulling tight, lead screw not straight)
//   - speed 0 but current high         -> really jammed there
//   - speed 0 and current ~0, FAULT LOW -> the driver cut out (supply dip / overcurrent)
//   - speed 0, current normal, count frozen while it visibly turns -> ENCODER not counting
// When you let go it prints a summary: counts moved, average and slowest speed, peak current.
//
// Commands (+ Enter):  pwm 70   change power (default 100)   ramp 150   soft start ms (0 = instant)
//                      z   count = 0      p   print now
// Compare: "pwm 100" + "ramp 0" (instant full power) vs "pwm 60" + "ramp 150" (what the umbrella code now does).

#include <Arduino.h>

const int PIN_EN = 6, PIN_PH = 7, PIN_SLEEP = 21, PIN_FAULT = 4, PIN_CS = 10, PIN_ENC_A = 1, PIN_ENC_B = 2;
const int DOWN_PH = HIGH;            // same as the umbrella code: HIGH = nut down (opening)
const uint32_t PRINT_MS = 200;
uint32_t rampMs = 150;               // soft start 0 -> full over this long ("ramp 0" = instant start, to compare)

volatile long enc = 0;
void IRAM_ATTR onA() { enc += (digitalRead(PIN_ENC_A) == digitalRead(PIN_ENC_B)) ? 1 : -1; }
void IRAM_ATTR onB() { enc += (digitalRead(PIN_ENC_A) != digitalRead(PIN_ENC_B)) ? 1 : -1; }
long count() { noInterrupts(); long c = enc; interrupts(); return -c; }   // -1 sign like the umbrella: down = up count

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmSetup() { ledcAttach(PIN_EN, 20000, 10); }
void pwm(int d) { ledcWrite(PIN_EN, d); }
#else
void pwmSetup() { ledcSetup(0, 20000, 10); ledcAttachPin(PIN_EN, 0); }
void pwm(int d) { ledcWrite(0, d); }
#endif

int   pwmPct = 100;
int   dir = 0;
float amps() { return analogReadMilliVolts(PIN_CS) * 2 / 1100.0f; }   // 1.1 V/A through the 10k/10k divider

// per-run stats for the summary
long     runStartCount = 0, lastCount = 0;
uint32_t runStartMs = 0, lastPrint = 0;
float    slowest = 1e9, peakA = 0;
int      faultSeen = 0;

void run(int d) {
  dir = d;
  runStartCount = lastCount = count(); runStartMs = lastPrint = millis();
  slowest = 1e9; peakA = 0; faultSeen = 0;
  digitalWrite(PIN_SLEEP, HIGH);
  digitalWrite(PIN_PH, d > 0 ? DOWN_PH : !DOWN_PH);
  pwm(0);                                          // loop() ramps it up
  Serial.printf("\n--- %s at %d %%, soft start %lu ms ---\n", d > 0 ? "DOWN (opening)" : "UP (folding)", pwmPct, (unsigned long)rampMs);
}

void stopMotor() {
  pwm(0); digitalWrite(PIN_SLEEP, LOW);
  if (!dir) return;
  dir = 0;
  float s = (millis() - runStartMs) / 1000.0f;
  long moved = count() - runStartCount;
  Serial.printf("--- stop: moved %ld counts in %.1f s = avg %.0f counts/s, slowest %.0f counts/s, peak %.2f A, FAULT low %d times\n",
                moved, s, s > 0 ? labs(moved) / s : 0, slowest < 1e9 ? slowest : 0, peakA, faultSeen);
}

// Arrow keys: ESC [ A / ESC [ B, repeated while held. "Held" = a repeat arrived recently.
int keyDir = 0; uint32_t lastKeyMs = 0; bool repeating = false;
bool keyHeld() { return keyDir && millis() - lastKeyMs < (repeating ? 150 : 650); }
void onArrow(int d) {
  uint32_t now = millis();
  if (d == keyDir && now - lastKeyMs < 650) repeating = true;
  else { repeating = false; stopMotor(); run(d); }
  keyDir = d; lastKeyMs = now;
}

void command(String s) {
  s.trim();
  if (s.startsWith("pwm ")) { pwmPct = constrain(s.substring(4).toInt(), 0L, 100L); Serial.printf("power %d %%\n", pwmPct); }
  else if (s.startsWith("ramp ")) { rampMs = constrain(s.substring(5).toInt(), 0L, 2000L); Serial.printf("soft start %lu ms\n", (unsigned long)rampMs); }
  else if (s == "z") { noInterrupts(); enc = 0; interrupts(); Serial.println("count = 0"); }
  else if (s == "p") Serial.printf("count %ld  CS %.2f A  FAULT %s\n", count(), amps(), digitalRead(PIN_FAULT) ? "ok" : "LOW");
  else if (s.length()) Serial.println("hold UP/DOWN arrow | pwm 70 | ramp 150 (0 = instant) | z | p");
}

void readSerial() {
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
      else if (line.length() < 30) { line += c; Serial.print(c); }
    }
  }
}

void setup() {
  pinMode(PIN_SLEEP, OUTPUT); digitalWrite(PIN_SLEEP, LOW);
  pinMode(PIN_PH, OUTPUT);
  pinMode(PIN_FAULT, INPUT_PULLUP);
  pinMode(PIN_ENC_A, INPUT_PULLUP); pinMode(PIN_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), onB, CHANGE);
  pwmSetup(); pwm(0);
  Serial.begin(115200);
  delay(1500);
  Serial.println("\nGizmo motor jog @ 100 % - hold UP / DOWN arrow. No safety stops: let go at the ends!");
  Serial.println("pwm 70 = change power, z = zero count, p = print");
}

void loop() {
  readSerial();
  if (keyDir && !keyHeld()) { keyDir = 0; stopMotor(); }
  if (dir && digitalRead(PIN_FAULT) == LOW) faultSeen++;
  uint32_t now = millis();
  if (dir) {                                       // soft start: the current surge of an instant start trips the driver
    float r = rampMs && now - runStartMs < rampMs ? (float)(now - runStartMs) / rampMs : 1.0f;
    pwm((int)(pwmPct * r * 1023 / 100));
  }
  if (dir && now - lastPrint >= PRINT_MS) {
    long c = count();
    float speed = labs(c - lastCount) * 1000.0f / (now - lastPrint);
    float a = amps();
    if (now - runStartMs > 300) slowest = min(slowest, speed);   // skip the spin-up
    peakA = max(peakA, a);
    Serial.printf("count %7ld   speed %6.0f counts/s   %.2f A   FAULT %s%s\n", c, speed, a,
                  digitalRead(PIN_FAULT) ? "ok " : "LOW", speed < 200 && now - runStartMs > 300 ? "   <-- SLOW / STUCK" : "");
    lastCount = c; lastPrint = now;
  }
}
