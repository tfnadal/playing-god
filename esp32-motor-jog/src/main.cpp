// Gizmo - minimal motor jog, for diagnosing stalls.
//
//   Hold DOWN arrow -> motor runs one way.   Hold UP arrow -> other way.   Release -> stop.
//   +  /  -         -> raise / lower the stall current limit by 0.05 A.
//
// Use `pio device monitor` (sends arrow keys immediately; the Arduino Serial Monitor can't).
// While running it prints current, encoder speed and whether the driver is at its hardware
// current limit, so you can see WHY it stops:
//   "STALL (software)"   -> current stayed above stallAmps   -> raise it with +
//   "HW-LIMIT" flag      -> DRV8874 is chopping at its resistor-set limit (~1.21 A with 6.8k)
//   rpm drops to 0 with neither -> motor simply out of torque at this DUTY_PCT

#include <Arduino.h>

// ---------- pins (SparkFun ESP32-S3 Thing Plus) ----------
const int PIN_EN = 5, PIN_PH = 6, PIN_SLEEP = 7, PIN_FAULT = 4, PIN_CS = 10, PIN_ENC_A = 1, PIN_ENC_B = 2;

// ---------- settings - edit these ----------
const int      DUTY_PCT  = 40;      // drive strength while a key is held (0-100)
float          stallAmps = 1.05f;   // stop if current stays above this...   (+/- keys change it)
const uint32_t STALL_MS  = 300;     // ...for this long
const int      DOWN_PH   = HIGH;    // PH level for the DOWN arrow - swap to LOW if it runs the wrong way
const float    COUNTS_PER_SCREW_TURN = 1496;   // 4 x 11 CPR x 34:1 (unverified) - only used for the rpm print

// ---------- PWM (works on Arduino-ESP32 core 2.x and 3.x) ----------
const int PWM_FREQ = 20000, PWM_BITS = 10, PWM_TOP = (1 << PWM_BITS) - 1;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmAttach() { ledcAttach(PIN_EN, PWM_FREQ, PWM_BITS); }
void pwmWrite(int duty) { ledcWrite(PIN_EN, duty); }
#else
void pwmAttach() { ledcSetup(0, PWM_FREQ, PWM_BITS); ledcAttachPin(PIN_EN, 0); }
void pwmWrite(int duty) { ledcWrite(0, duty); }
#endif

// ---------- encoder ----------
volatile long encCount = 0;
void IRAM_ATTR onEncA() { encCount += (digitalRead(PIN_ENC_A) == digitalRead(PIN_ENC_B)) ? 1 : -1; }
void IRAM_ATTR onEncB() { encCount += (digitalRead(PIN_ENC_A) != digitalRead(PIN_ENC_B)) ? 1 : -1; }

float readAmps() { return analogReadMilliVolts(PIN_CS) * 2.0f / 1100.0f; }   // 1.1 V/A, 10k/10k divider

// ---------- key handling ----------
// Holding a key gives one press, a ~500 ms pause, then auto-repeat every ~30 ms.
// So the first press is allowed 650 ms, and once repeating the motor stops 150 ms after release.
int keyDir = 0;                 // +1 down, -1 up, 0 none
uint32_t lastKeyMs = 0;
bool repeating = false;
bool keyHeld() { return keyDir && millis() - lastKeyMs < (repeating ? 150 : 650); }

bool running = false, stalled = false;
uint32_t runStart, overSince, lastPrint;
long countAtStart, countAtPrint;
float amps = 0, peakAmps = 0;

void stopMotor(const char *why) {
  pwmWrite(0);                                   // EN low = brake
  digitalWrite(PIN_SLEEP, LOW);                  // driver off (lead screw self-locks)
  running = false;
  Serial.printf("%s: %.1f s, %+ld counts, peak %.2f A\n", why, (millis() - runStart) / 1000.0f,
                encCount - countAtStart, peakAmps);
}

void onArrow(int dir) {
  uint32_t now = millis();
  if (dir == keyDir && now - lastKeyMs < 650) repeating = true;     // same key still held
  else { repeating = false; stalled = false; if (running) stopMotor("direction change"); }
  keyDir = dir; lastKeyMs = now;
}

void readKeys() {               // arrow keys arrive as ESC [ A (up) / ESC [ B (down)
  static int esc = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (esc == 0 && c == 27) esc = 1;
    else if (esc == 1 && c == '[') esc = 2;
    else if (esc == 2) { esc = 0; if (c == 'A') onArrow(-1); if (c == 'B') onArrow(+1); }
    else {
      esc = 0;
      if (c == '+' || c == '=') stallAmps = min(stallAmps + 0.05f, 1.5f);
      if (c == '-' || c == '_') stallAmps = max(stallAmps - 0.05f, 0.1f);
      if (c == '+' || c == '=' || c == '-' || c == '_') Serial.printf("stall limit %.2f A\n", stallAmps);
    }
  }
}

void setup() {
  pinMode(PIN_SLEEP, OUTPUT); digitalWrite(PIN_SLEEP, LOW);
  pinMode(PIN_PH, OUTPUT);
  pinMode(PIN_FAULT, INPUT_PULLUP);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onEncA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), onEncB, CHANGE);
  analogSetPinAttenuation(PIN_CS, ADC_11db);
  pwmAttach(); pwmWrite(0);
  Serial.begin(115200);
  delay(1500);
  Serial.printf("\nmotor jog: hold DOWN/UP arrow. +/- stall limit (now %.2f A). duty %d%%\n", stallAmps, DUTY_PCT);
}

void loop() {
  readKeys();
  delay(5);
  amps += (readAmps() - amps) * 0.3f;

  if (!keyHeld()) {
    if (running) stopMotor("released");
    keyDir = 0; stalled = false;
    return;
  }
  if (stalled) return;          // wait for the key to be released

  if (!running) {               // start
    digitalWrite(PIN_SLEEP, HIGH); delay(2);
    digitalWrite(PIN_PH, keyDir > 0 ? DOWN_PH : !DOWN_PH);
    running = true; runStart = lastPrint = millis(); overSince = 0; peakAmps = 0;
    countAtStart = countAtPrint = encCount;
    Serial.printf("%s at %d%%\n", keyDir > 0 ? "DOWN" : "UP", DUTY_PCT);
  }

  uint32_t t = millis() - runStart;
  float ramp = t < 100 ? t / 100.0f : 1.0f;                 // 100 ms soft start
  pwmWrite((int)(DUTY_PCT / 100.0f * ramp * PWM_TOP));
  peakAmps = max(peakAmps, amps);

  // software stall limit
  if (amps >= stallAmps) { if (!overSince) overSince = millis(); }
  else overSince = 0;
  if (overSince && millis() - overSince > STALL_MS) {
    stalled = true;
    stopMotor("STALL (software) - release key; raise limit with +");
    return;
  }

  if (millis() - lastPrint >= 100) {
    long c = encCount;
    float rpm = (c - countAtPrint) / COUNTS_PER_SCREW_TURN / ((millis() - lastPrint) / 60000.0f);
    Serial.printf("%-4s %3d%%  %.2f A (limit %.2f)  screw %+6.1f rpm  cnt %+7ld%s\n",
                  keyDir > 0 ? "DOWN" : "UP", DUTY_PCT, amps, stallAmps, rpm, c - countAtStart,
                  digitalRead(PIN_FAULT) == LOW ? "  HW-LIMIT" : "");
    countAtPrint = c; lastPrint = millis();
  }
}
