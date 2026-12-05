// Gizmo - 7 LED seed strands, RAIN and SUN
// Board: SparkFun ESP32-S3 Thing Plus (same board as the motor; these pins don't clash with it).
// Strands 1-6: 220R is in the cable. Strand 7: 220R (R7) on the board. 5 V and GND from the power board.
//
// RAIN: random drops in dark blue / teal / light blue / purple that flash and fade
// SUN:  all strands pulse together: the orange -> yellow beam runs down every strand at once
//       while the pattern fades on and off (set SUN_PULSE = false for the rotating ray)
//
// Serial Monitor (115200), type then Enter:
//   r  rain      s  sun      t  colour test (red, green, blue)
//   i  identify: strand 1 lights 1 seed, strand 2 lights 2 seeds ... for 4 s
// Modes also swap every MODE_SECONDS.
//
// Power: everything shares a 2 A supply with the motor, so the total LED current is
// estimated every frame and scaled down to LED_BUDGET_MA.

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

// ---------- settings ----------
const uint8_t LED_PINS[]        = {12, 18, 17, 16, 15, 14, 42};   // strands 1-6 = J3 pins 1-6 (rows P-U), 7 = own lead
                                                                   // GPIO12 is shared with the micro-SD slot: keep it empty
const int     NUM_STRANDS       = sizeof(LED_PINS);
const int     PIXELS_PER_STRAND = 20;          // seeds on each strand
const uint8_t BRIGHTNESS        = 80;          // 0-255 overall cap
const int     MODE_SECONDS      = 10;          // auto-switch time, 0 = never
const int     LED_BUDGET_MA     = 800;         // max estimated current for all LEDs together
const float   MA_PER_CHANNEL    = 20.0;        // WS2812-type seed, one colour at full = ~20 mA
#define COLOR_ORDER NEO_BGR                    // same as your single-strand test

struct RGB { uint8_t r, g, b; };

// ---- your colours, true {R, G, B} ----
const RGB RAIN[] = {
  {0,     0, 180},   // dark blue
  {0,   130, 130},   // teal
  {0,    20,  80},   // light blue
  {180,   0, 255},   // purple
};
const RGB SUN_DARK_ORANGE  = {255,  20, 0};
const RGB SUN_LIGHT_ORANGE = {127,  25, 0};
const RGB SUN_YELLOW       = {255, 150, 0};

// ---- rain ----
const int   NUM_RAIN    = sizeof(RAIN) / sizeof(RAIN[0]);
const float DROP_CHANCE = 0.04;   // chance per pixel per frame of a new drop
const float DROP_FADE   = 0.97;   // 0.8 = short drops, 0.97 = long drops

// ---- sun ----
const float BEAM_SPEED   = 0.35;  // pixels per frame
const float BEAM_LENGTH  = 10.0;  // tail length in pixels
const float SUN_GLOW     = 0.15;  // background glow (yellow at this level)
const bool  SUN_PULSE     = true;  // true: all strands pulse together; false: rotating ray (previous version)
const float PULSE_SECONDS = 2.0;   // one pulse: fade in, beam down every strand, fade to off
const float PULSE_OFF     = 0.25;  // fraction of each pulse that stays fully off
const float RAY_DELAY     = 6.0;   // ray mode only: pixels before the next strand starts (min ~4.3)

// ---------- state ----------
Adafruit_NeoPixel *strand[NUM_STRANDS];
RGB   frame[NUM_STRANDS][PIXELS_PER_STRAND];   // colour before brightness/budget
float level[NUM_STRANDS][PIXELS_PER_STRAND];
uint8_t dropColour[NUM_STRANDS][PIXELS_PER_STRAND];
float beamPos = 0;
enum Mode { RAIN_MODE, SUN_MODE };
Mode mode = RAIN_MODE;
unsigned long lastSwitch = 0;

RGB scale(RGB c, float k) { return { (uint8_t)(c.r * k), (uint8_t)(c.g * k), (uint8_t)(c.b * k) }; }
RGB mix(RGB a, RGB b, float t) {
  return { (uint8_t)(a.r + (b.r - a.r) * t), (uint8_t)(a.g + (b.g - a.g) * t), (uint8_t)(a.b + (b.b - a.b) * t) };
}

// Push frame[][] to the strands with brightness and the current budget applied.
void showFrame() {
  float k = BRIGHTNESS / 255.0;
  uint32_t sum = 0;                                         // sum of all channel values
  for (int s = 0; s < NUM_STRANDS; s++)
    for (int i = 0; i < PIXELS_PER_STRAND; i++) sum += frame[s][i].r + frame[s][i].g + frame[s][i].b;
  float ma = sum / 255.0 * k * MA_PER_CHANNEL;
  if (ma > LED_BUDGET_MA) k *= LED_BUDGET_MA / ma;
  for (int s = 0; s < NUM_STRANDS; s++) {
    for (int i = 0; i < PIXELS_PER_STRAND; i++) {
      RGB c = scale(frame[s][i], k);
      strand[s]->setPixelColor(i, c.r, c.g, c.b);
    }
    strand[s]->show();
  }
}

void fillAll(RGB c) {
  for (int s = 0; s < NUM_STRANDS; s++)
    for (int i = 0; i < PIXELS_PER_STRAND; i++) frame[s][i] = c;
}

void colourTest() {
  const RGB test[] = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}};
  const char *names[] = {"RED", "GREEN", "BLUE"};
  for (int t = 0; t < 3; t++) {
    Serial.printf("Colour test: all strands should be %s\n", names[t]);
    fillAll(test[t]); showFrame(); delay(1000);
  }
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

void rain() {
  for (int s = 0; s < NUM_STRANDS; s++)
    for (int i = 0; i < PIXELS_PER_STRAND; i++) {
      if (random(10000) < DROP_CHANCE * 10000) { level[s][i] = 1.0; dropColour[s][i] = random(NUM_RAIN); }
      level[s][i] *= DROP_FADE;
      frame[s][i] = scale(RAIN[dropColour[s][i]], level[s][i]);
    }
}

RGB beamColour(float d) {                                   // d = distance behind the beam head
  if (d < -1 || d > BEAM_LENGTH) return scale(SUN_YELLOW, SUN_GLOW);
  float k = d < 0 ? 1 + d : 1 - d / BEAM_LENGTH;            // soft front, fading tail
  RGB col = k > 0.5 ? mix(SUN_DARK_ORANGE, SUN_LIGHT_ORANGE, (k - 0.5) * 2)
                    : mix(SUN_YELLOW, SUN_DARK_ORANGE, k * 2);
  return scale(col, max(k, SUN_GLOW));
}

// PULSE: every strand at once. Each pulse the beam runs down all strands together while the
// whole pattern fades up and back down to fully off, then a short dark gap.
void sunPulse() {
  float phase = fmodf(millis() / 1000.0f, PULSE_SECONDS) / PULSE_SECONDS;     // 0..1
  float on = 1.0f - PULSE_OFF;
  float env = 0, head = -100;
  if (phase < on) {
    float p = phase / on;                                    // 0..1 through the lit part
    env = 0.5f - 0.5f * cosf(2 * PI * p);                    // smooth up and down to 0
    head = p * (PIXELS_PER_STRAND + BEAM_LENGTH);            // beam runs top to bottom once
  }
  for (int s = 0; s < NUM_STRANDS; s++)
    for (int i = 0; i < PIXELS_PER_STRAND; i++)
      frame[s][i] = scale(beamColour(head - i), env);
}

// RAY: the beam runs down strand 1, then strand 2 starts RAY_DELAY pixels later, and so on
// round all strands and back to strand 1, like a rotating sunbeam.
void sunRay() {
  const float cycle = RAY_DELAY * NUM_STRANDS;
  beamPos += BEAM_SPEED;
  if (beamPos >= cycle) beamPos -= cycle;
  for (int s = 0; s < NUM_STRANDS; s++) {
    float head = beamPos - RAY_DELAY * s;
    if (head < -BEAM_LENGTH) head += cycle;
    for (int i = 0; i < PIXELS_PER_STRAND; i++) frame[s][i] = beamColour(head - i);
  }
}

void sun() { if (SUN_PULSE) sunPulse(); else sunRay(); }

void setMode(Mode m) {
  mode = m; lastSwitch = millis(); beamPos = 0;
  Serial.println(m == RAIN_MODE ? "RAIN" : "SUN");
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  for (int s = 0; s < NUM_STRANDS; s++) {
    strand[s] = new Adafruit_NeoPixel(PIXELS_PER_STRAND, LED_PINS[s], COLOR_ORDER + NEO_KHZ800);
    strand[s]->begin();
    strand[s]->clear();
    strand[s]->show();
  }
  randomSeed(esp_random());
  Serial.printf("Gizmo LEDs: %d strands x %d seeds, budget %d mA\n", NUM_STRANDS, PIXELS_PER_STRAND, LED_BUDGET_MA);
  colourTest();
  Serial.println("r rain, s sun, t colour test, i identify");
  setMode(RAIN_MODE);
}

void loop() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line == "r") setMode(RAIN_MODE);
      else if (line == "s") setMode(SUN_MODE);
      else if (line == "t") colourTest();
      else if (line == "i") identify();
      else if (line.length()) Serial.println("r rain, s sun, t colour test, i identify");
      line = "";
    } else line += c;
  }
  if (MODE_SECONDS > 0 && millis() - lastSwitch > MODE_SECONDS * 1000UL)
    setMode(mode == RAIN_MODE ? SUN_MODE : RAIN_MODE);

  if (mode == RAIN_MODE) rain(); else sun();
  showFrame();
  delay(20);                                               // ~50 frames per second
}
