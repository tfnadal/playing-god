// Gizmo - combined test: motor (DRV8874 + encoder) and 7 LED strands on one ESP32-S3 Thing Plus.
// Wiring = perfboard v2: EN 6, PH 7, SLEEP 21, CS 10, encoder A 1 / B 2, PMODE tied to GND.
// LEDs: strands 1-6 on GPIO 12, 18, 17, 16, 15, 14 (J3), strand 7 on GPIO 42.
//
// Serial 115200 via `pio device monitor` (it sends arrow keys straight away).
//   MOTOR   hold DOWN / UP arrow   run down (open) / up (fold), release to stop
//           0-100                  go to that position (%)
//           s                      stop        z   this is 0 %  (fold it first)     p   print
//   LEDS    rain | sun | off       pattern
//           test                   all strands red, green, blue (motor stops first)
//           id                     strand n lights n seeds, and prints its GPIO
//           b 0-255                brightness
//   BOTH    demo                   open with SUN, pause, fold with RAIN, pause, repeat ("s" ends it)
//
// Power: the LEDs are held to LED_BUDGET_MA, and to LED_MOVING_MA while the motor runs, so the
// motor gets most of the 2 A supply when it needs it.

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

// ================= MOTOR SETTINGS =================
const int PIN_EN = 6, PIN_PH = 7, PIN_SLEEP = 21, PIN_CS = 10, PIN_ENC_A = 1, PIN_ENC_B = 2;
const int      SPEED_PCT     = 60;      // PWM duty while moving (0-100)
const int      DOWN_PH       = HIGH;    // PH level that moves the nut down (opens) - swap if backwards
const int      ENC_SIGN      = 1;       // -1 if the count falls while running down
long           STROKE_COUNTS = 25600;   // counts folded -> inside-out. MEASURE: fold, z, hold DOWN to the end, p
const long     DEADBAND      = 50;      // stop within this many counts of the target
const uint32_t MAX_RUN_MS    = 30000;   // safety: stop any run longer than this

// ================= LED SETTINGS =================
const uint8_t LED_PINS[]        = {12, 18, 17, 16, 15, 14, 42};   // strands 1-7 (keep the micro-SD slot empty: GPIO12)
const int     NUM_STRANDS       = sizeof(LED_PINS);
const int     PIXELS_PER_STRAND = 20;
uint8_t       brightness        = 80;          // 0-255 ("b" command changes it)
const int     LED_BUDGET_MA     = 800;         // all LEDs together, motor stopped
const int     LED_MOVING_MA     = 300;         // all LEDs together, motor running
const float   MA_PER_CHANNEL    = 20.0;
#define COLOR_ORDER NEO_BGR

struct RGB { uint8_t r, g, b; };
const RGB RAIN[] = { {0, 0, 180}, {0, 130, 130}, {0, 20, 80}, {180, 0, 255} };   // dark blue, teal, light blue, purple
const RGB SUN_DARK_ORANGE = {255, 20, 0}, SUN_LIGHT_ORANGE = {127, 25, 0}, SUN_YELLOW = {255, 150, 0};
const int   NUM_RAIN = sizeof(RAIN) / sizeof(RAIN[0]);
const float DROP_CHANCE = 0.04, DROP_FADE = 0.97;
const float BEAM_LENGTH = 10.0, SUN_GLOW = 0.15;
const float PULSE_SECONDS = 2.0, PULSE_OFF = 0.25;   // sun: all strands pulse together

// ================= PWM (core 2.x and 3.x) =================
const int PWM_TOP = 1023;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmSetup() { ledcAttach(PIN_EN, 20000, 10); }
void pwm(int d) { ledcWrite(PIN_EN, d); }
#else
void pwmSetup() { ledcSetup(0, 20000, 10); ledcAttachPin(PIN_EN, 0); }
void pwm(int d) { ledcWrite(0, d); }
#endif

// ================= MOTOR =================
volatile long enc = 0;
void IRAM_ATTR onA() { enc += (digitalRead(PIN_ENC_A) == digitalRead(PIN_ENC_B)) ? 1 : -1; }
void IRAM_ATTR onB() { enc += (digitalRead(PIN_ENC_A) != digitalRead(PIN_ENC_B)) ? 1 : -1; }
long count() { noInterrupts(); long c = enc; interrupts(); return c * ENC_SIGN; }

int dir = 0;                 // +1 down (opening), -1 up (folding), 0 stopped
bool toTarget = false;
long target = 0;
uint32_t runStart = 0;
float amps() { return analogReadMilliVolts(PIN_CS) * 2 / 1100.0; }   // 1.1 V/A, 10k/10k divider

void printPos() {
  long c = count();
  Serial.printf("pos %5.1f %%  count %6ld  CS %.2f A%s\n", 100.0 * c / STROKE_COUNTS, c, amps(),
                dir > 0 ? "  (down)" : dir < 0 ? "  (up)" : "");
}
void run(int d) {
  dir = d; runStart = millis();
  digitalWrite(PIN_SLEEP, HIGH);
  digitalWrite(PIN_PH, d > 0 ? DOWN_PH : !DOWN_PH);
  pwm(SPEED_PCT * PWM_TOP / 100);
}
void stopMotor() {
  pwm(0); digitalWrite(PIN_SLEEP, LOW);
  dir = 0; toTarget = false;
  printPos();
}
bool goTo(long pct) {
  target = constrain(pct, 0L, 100L) * STROKE_COUNTS / 100;
  long e = target - count();
  if (labs(e) <= DEADBAND) return false;
  toTarget = true; run(e > 0 ? +1 : -1);
  return true;
}

// ================= LEDS =================
Adafruit_NeoPixel *strand[NUM_STRANDS];
RGB   frame[NUM_STRANDS][PIXELS_PER_STRAND];
float level[NUM_STRANDS][PIXELS_PER_STRAND];
uint8_t dropColour[NUM_STRANDS][PIXELS_PER_STRAND];
enum LedMode { LED_OFF, LED_RAIN, LED_SUN };
LedMode ledMode = LED_RAIN;

RGB scale(RGB c, float k) { return { (uint8_t)(c.r * k), (uint8_t)(c.g * k), (uint8_t)(c.b * k) }; }
RGB mix(RGB a, RGB b, float t) { return { (uint8_t)(a.r + (b.r - a.r) * t), (uint8_t)(a.g + (b.g - a.g) * t), (uint8_t)(a.b + (b.b - a.b) * t) }; }
void fillAll(RGB c) { for (int s = 0; s < NUM_STRANDS; s++) for (int i = 0; i < PIXELS_PER_STRAND; i++) frame[s][i] = c; }

void showFrame() {
  float k = brightness / 255.0;
  uint32_t sum = 0;
  for (int s = 0; s < NUM_STRANDS; s++)
    for (int i = 0; i < PIXELS_PER_STRAND; i++) sum += frame[s][i].r + frame[s][i].g + frame[s][i].b;
  float ma = sum / 255.0 * k * MA_PER_CHANNEL;
  int budget = dir ? LED_MOVING_MA : LED_BUDGET_MA;
  if (ma > budget) k *= budget / ma;
  for (int s = 0; s < NUM_STRANDS; s++) {
    for (int i = 0; i < PIXELS_PER_STRAND; i++) { RGB c = scale(frame[s][i], k); strand[s]->setPixelColor(i, c.r, c.g, c.b); }
    strand[s]->show();
  }
}

void rain() {
  for (int s = 0; s < NUM_STRANDS; s++)
    for (int i = 0; i < PIXELS_PER_STRAND; i++) {
      if (random(10000) < DROP_CHANCE * 10000) { level[s][i] = 1.0; dropColour[s][i] = random(NUM_RAIN); }
      level[s][i] *= DROP_FADE;
      frame[s][i] = scale(RAIN[dropColour[s][i]], level[s][i]);
    }
}
RGB beamColour(float d) {
  if (d < -1 || d > BEAM_LENGTH) return scale(SUN_YELLOW, SUN_GLOW);
  float k = d < 0 ? 1 + d : 1 - d / BEAM_LENGTH;
  RGB col = k > 0.5 ? mix(SUN_DARK_ORANGE, SUN_LIGHT_ORANGE, (k - 0.5) * 2) : mix(SUN_YELLOW, SUN_DARK_ORANGE, k * 2);
  return scale(col, max(k, SUN_GLOW));
}
void sun() {                                                 // all strands pulse together
  float phase = fmodf(millis() / 1000.0f, PULSE_SECONDS) / PULSE_SECONDS;
  float on = 1.0f - PULSE_OFF, env = 0, head = -100;
  if (phase < on) { float p = phase / on; env = 0.5f - 0.5f * cosf(2 * PI * p); head = p * (PIXELS_PER_STRAND + BEAM_LENGTH); }
  for (int s = 0; s < NUM_STRANDS; s++)
    for (int i = 0; i < PIXELS_PER_STRAND; i++) frame[s][i] = scale(beamColour(head - i), env);
}
void colourTest() {
  const RGB test[] = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}};
  const char *names[] = {"RED", "GREEN", "BLUE"};
  for (int t = 0; t < 3; t++) { Serial.printf("LED test: all strands %s\n", names[t]); fillAll(test[t]); showFrame(); delay(1000); }
  fillAll({0, 0, 0}); showFrame();
}
void identify() {
  Serial.println("Identify: strand n lights n seeds (green)");
  for (int s = 0; s < NUM_STRANDS; s++) {
    Serial.printf("  strand %d = GPIO %d\n", s + 1, LED_PINS[s]);
    for (int i = 0; i < PIXELS_PER_STRAND; i++) frame[s][i] = i <= s ? RGB{0, 255, 0} : RGB{0, 0, 0};
  }
  showFrame(); delay(4000);
}
void setLeds(LedMode m) { ledMode = m; Serial.println(m == LED_RAIN ? "LEDs: rain" : m == LED_SUN ? "LEDs: sun" : "LEDs: off"); }

// ================= DEMO (both together) =================
enum DemoStep { DEMO_IDLE, DEMO_OPENING, DEMO_PAUSE_OPEN, DEMO_CLOSING, DEMO_PAUSE_CLOSED };
DemoStep demo = DEMO_IDLE;
uint32_t demoT = 0;
const uint32_t DEMO_PAUSE_MS = 4000;
void demoTick() {
  switch (demo) {
    case DEMO_OPENING:      if (!dir) { demo = DEMO_PAUSE_OPEN; demoT = millis(); } break;
    case DEMO_PAUSE_OPEN:   if (millis() - demoT > DEMO_PAUSE_MS) { setLeds(LED_RAIN); demo = DEMO_CLOSING; if (!goTo(0)) demo = DEMO_PAUSE_CLOSED, demoT = millis(); } break;
    case DEMO_CLOSING:      if (!dir) { demo = DEMO_PAUSE_CLOSED; demoT = millis(); } break;
    case DEMO_PAUSE_CLOSED: if (millis() - demoT > DEMO_PAUSE_MS) { setLeds(LED_SUN); demo = DEMO_OPENING; if (!goTo(100)) demo = DEMO_PAUSE_OPEN, demoT = millis(); } break;
    default: break;
  }
}

// ================= INPUT =================
int keyDir = 0; uint32_t lastKeyMs = 0; bool repeating = false;
bool keyHeld() { return keyDir && millis() - lastKeyMs < (repeating ? 150 : 650); }
void onArrow(int d) {
  uint32_t now = millis();
  demo = DEMO_IDLE;
  if (d == keyDir && now - lastKeyMs < 650) repeating = true;
  else { repeating = false; if (dir) stopMotor(); run(d); }
  keyDir = d; lastKeyMs = now;
}
void help() {
  Serial.println("motor: hold UP/DOWN arrow | 0-100 | s stop | z zero | p print");
  Serial.println("leds:  rain | sun | off | test | id | b 0-255      both: demo      check: enc");
}
void command(String s) {
  s.trim();
  if (s == "") return;
  if (s == "s")         { demo = DEMO_IDLE; stopMotor(); }
  else if (s == "p")    printPos();
  else if (s == "z")    { noInterrupts(); enc = 0; interrupts(); Serial.println("this is now 0 %"); }
  else if (s == "rain") setLeds(LED_RAIN);
  else if (s == "sun")  setLeds(LED_SUN);
  else if (s == "off")  setLeds(LED_OFF);
  else if (s == "test") { demo = DEMO_IDLE; if (dir) stopMotor(); colourTest(); }
  else if (s == "id")   { demo = DEMO_IDLE; if (dir) stopMotor(); identify(); }
  else if (s.startsWith("b ")) { brightness = constrain(s.substring(2).toInt(), 0L, 255L); Serial.printf("brightness %d\n", brightness); }
  else if (s == "demo") { Serial.println("demo: open with sun, fold with rain (s to stop)"); demo = DEMO_PAUSE_CLOSED; demoT = millis() - DEMO_PAUSE_MS; }
  else if (s == "enc")  {                                  // raw encoder check: turn the motor by hand or run it
    Serial.println("encoder raw for 5 s (A B count) - turn the shaft or hold an arrow in another go");
    uint32_t t0 = millis(); int la = -1, lb = -1;
    while (millis() - t0 < 5000) {
      int a = digitalRead(PIN_ENC_A), b = digitalRead(PIN_ENC_B);
      if (a != la || b != lb) { Serial.printf("A %d  B %d  count %ld\n", a, b, count()); la = a; lb = b; }
      delay(2);
    }
    Serial.println("done");
  }
  else if (s == "help" || s == "?") help();
  else if (isDigit(s[0])) {
    demo = DEMO_IDLE; keyDir = 0;
    long pct = constrain(s.toInt(), 0L, 100L);
    if (goTo(pct)) Serial.printf("going to %ld %%\n", pct); else Serial.println("already there");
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
  pinMode(PIN_ENC_A, INPUT_PULLUP); pinMode(PIN_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), onB, CHANGE);
  pwmSetup(); pwm(0);
  for (int s = 0; s < NUM_STRANDS; s++) {
    strand[s] = new Adafruit_NeoPixel(PIXELS_PER_STRAND, LED_PINS[s], COLOR_ORDER + NEO_KHZ800);
    strand[s]->begin(); strand[s]->clear(); strand[s]->show();
  }
  randomSeed(esp_random());
  Serial.begin(115200);
  delay(1500);
  Serial.println("\nGizmo test: motor + LEDs. Fold it, send z, then:");
  help();
}

void loop() {
  readSerial();

  // motor
  if (keyDir && !keyHeld()) { keyDir = 0; if (dir) stopMotor(); }
  if (toTarget) { long e = target - count(); if (labs(e) <= DEADBAND || (e > 0) != (dir > 0)) stopMotor(); }
  if (dir && millis() - runStart > MAX_RUN_MS) { Serial.println("timeout"); demo = DEMO_IDLE; stopMotor(); }
  demoTick();
  static uint32_t lastPrint = 0;
  if (dir && millis() - lastPrint > 250) { lastPrint = millis(); printPos(); }

  // LEDs, ~50 frames per second without blocking the motor
  static uint32_t lastFrame = 0;
  if (millis() - lastFrame >= 20) {
    lastFrame = millis();
    if (ledMode == LED_RAIN) rain(); else if (ledMode == LED_SUN) sun(); else fillAll({0, 0, 0});
    showFrame();
  }
}
