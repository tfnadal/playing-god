// Gizmo - simple motor control. PWM + direction to the DRV8874, encoder count = position.
// Position is linear: 0 % = folded, 100 % = inside-out, in encoder counts. No current logic -
// the DRV8874's own current limit (VREF resistor) protects the motor and supply.
//
// Serial 115200 via `pio device monitor` (sends arrow keys immediately; the Arduino Serial
// Monitor can't):
//   hold DOWN / UP arrow   run down (open) / up (fold), release to stop - for testing and calibrating
//   0-100 + Enter          go to that position (%)
//   s + Enter              stop
//   z + Enter              call where it is now 0 %   (do this with the umbrella folded, after every power-up)
//   p + Enter              print position
//
// Calibrate once: fold it, z, hold DOWN until fully inside-out, p -> put that count in STROKE_COUNTS.
// If p shows the count going DOWN while DOWN is held, set ENC_SIGN to -1.

#include <Arduino.h>

const int PIN_EN = 6, PIN_PH = 7, PIN_SLEEP = 21, PIN_CS = 10, PIN_ENC_A = 1, PIN_ENC_B = 2;   // perfboard v2 (PMODE tied to GND)

// ---------- settings ----------
const int      SPEED_PCT     = 60;      // PWM duty while moving (0-100)
const int      DOWN_PH       = HIGH;    // PH level that moves the nut down (opens) - swap if backwards
const int      ENC_SIGN      = 1;       // -1 if the count falls while running down
long           STROKE_COUNTS = 25600;   // counts from folded to inside-out (17.12 turns x 1496, MEASURE IT)
const long     DEADBAND      = 50;      // stop within this many counts of the target
const uint32_t MAX_RUN_MS    = 15000;   // safety: stop any run longer than this

// ---------- PWM (Arduino-ESP32 core 2.x and 3.x) ----------
const int PWM_TOP = 1023;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmSetup() { ledcAttach(PIN_EN, 20000, 10); }
void pwm(int d) { ledcWrite(PIN_EN, d); }
#else
void pwmSetup() { ledcSetup(0, 20000, 10); ledcAttachPin(PIN_EN, 0); }
void pwm(int d) { ledcWrite(0, d); }
#endif

// ---------- encoder ----------
volatile long enc = 0;
void IRAM_ATTR onA() { enc += (digitalRead(PIN_ENC_A) == digitalRead(PIN_ENC_B)) ? 1 : -1; }
void IRAM_ATTR onB() { enc += (digitalRead(PIN_ENC_A) != digitalRead(PIN_ENC_B)) ? 1 : -1; }
long count() { noInterrupts(); long c = enc; interrupts(); return c * ENC_SIGN; }

// ---------- motor ----------
int dir = 0;                 // +1 down (opening), -1 up (folding), 0 stopped
bool toTarget = false;
long target = 0;
uint32_t runStart = 0;

void print() {
  long c = count();
  float amps = analogReadMilliVolts(PIN_CS) * 2 / 1100.0;   // CS pin, 1.1 V/A, 10k/10k divider
  Serial.printf("pos %5.1f %%  count %6ld  CS %.2f A%s\n", 100.0 * c / STROKE_COUNTS, c, amps,
                dir > 0 ? "  (down)" : dir < 0 ? "  (up)" : "");
}

void run(int d) {
  dir = d; runStart = millis();
  digitalWrite(PIN_SLEEP, HIGH);
  digitalWrite(PIN_PH, d > 0 ? DOWN_PH : !DOWN_PH);
  pwm(SPEED_PCT * PWM_TOP / 100);
}

void stop() {
  pwm(0);                          // brake
  digitalWrite(PIN_SLEEP, LOW);    // driver off - the lead screw holds position by itself
  dir = 0; toTarget = false;
  print();
}

// ---------- arrow keys (hold to jog, same scheme as esp32-motor-jog) ----------
// Holding a key gives one press, a ~500 ms pause, then auto-repeat every ~30 ms.
// So the first press is allowed 650 ms, and once repeating the motor stops 150 ms after release.
int keyDir = 0;                 // +1 down, -1 up, 0 none
uint32_t lastKeyMs = 0;
bool repeating = false;
bool keyHeld() { return keyDir && millis() - lastKeyMs < (repeating ? 150 : 650); }

void onArrow(int d) {
  uint32_t now = millis();
  if (d == keyDir && now - lastKeyMs < 650) repeating = true;   // same key still held
  else {
    repeating = false;
    if (dir) stop();                                            // cancel a target move / reverse
    run(d);
  }
  keyDir = d; lastKeyMs = now;
}

// ---------- typed commands ----------
void command(String s) {
  s.trim();
  if (s == "") return;
  if (s == "s") stop();
  else if (s == "p") print();
  else if (s == "z") { noInterrupts(); enc = 0; interrupts(); Serial.println("this is now 0 %"); }
  else if (isDigit(s[0])) {
    long pct = constrain(s.toInt(), 0L, 100L);
    target = pct * STROKE_COUNTS / 100;
    long e = target - count();
    if (labs(e) <= DEADBAND) { Serial.println("already there"); return; }
    keyDir = 0;
    toTarget = true;
    run(e > 0 ? +1 : -1);
    Serial.printf("going to %ld %%\n", pct);
  }
  else Serial.println("hold UP/DOWN arrow, or 0-100 / s / z / p + Enter");
}

void readSerial() {             // arrow keys arrive as ESC [ A (up) / ESC [ B (down)
  static int esc = 0;
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (esc == 0 && c == 27) esc = 1;
    else if (esc == 1 && c == '[') esc = 2;
    else if (esc == 2) { esc = 0; if (c == 'A') onArrow(-1); if (c == 'B') onArrow(+1); }
    else {
      esc = 0;
      if (c == '\n' || c == '\r') { if (line.length()) Serial.println(); command(line); line = ""; }
      else if (c == 8 || c == 127) {                              // backspace
        if (line.length()) { line.remove(line.length() - 1); Serial.print("\b \b"); }
      }
      else if (isPrintable(c)) { line += c; Serial.print(c); }   // echo what's typed
    }
  }
}

void setup() {
  pinMode(PIN_SLEEP, OUTPUT); digitalWrite(PIN_SLEEP, LOW);
  pinMode(PIN_PH, OUTPUT);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), onB, CHANGE);
  pwmSetup(); pwm(0);
  Serial.begin(115200);
  delay(1500);
  Serial.println("\nGizmo motor - fold it, send z, then hold UP/DOWN arrow or type 0-100 / s / p");
}

void loop() {
  readSerial();

  if (keyDir && !keyHeld()) { keyDir = 0; if (dir) stop(); }   // arrow released

  if (toTarget) {
    long e = target - count();
    if (labs(e) <= DEADBAND || (e > 0) != (dir > 0)) stop();   // arrived, or went past
  }
  if (dir && millis() - runStart > MAX_RUN_MS) { Serial.println("timeout"); stop(); }   // a held arrow stays stopped until released

  static uint32_t lastPrint = 0;
  if (dir && millis() - lastPrint > 250) { lastPrint = millis(); print(); }
}
