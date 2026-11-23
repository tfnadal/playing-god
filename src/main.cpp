// ESP32 NeoPixel seeds - RAIN and SUN test
// Library: Adafruit NeoPixel
//
// RAIN: random drops in dark blue / teal / light blue / purple that flash and fade
// SUN:  an orange -> yellow beam travelling down the strip over a dim yellow glow
//
// On power-up the strip shows RED, GREEN, BLUE for 1 s each. If those colours are
// wrong, change COLOR_ORDER below until they match. All colours below are plain
// {R, G, B} - once the test shows the right colours, everything else will too.
//
// Switches mode every MODE_SECONDS, or type 'r' / 's' in the Serial Monitor (115200).

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

#define LED_PIN      16
#define NUM_PIXELS   20          // number of seeds
#define BRIGHTNESS   80          // 0-255 overall cap
#define MODE_SECONDS 10          // auto-switch time, 0 = never switch
#define COLOR_ORDER  NEO_BGR     // was NEO_GBR (swapped green/blue). Fallbacks: NEO_RGB, NEO_GRB

Adafruit_NeoPixel strip(NUM_PIXELS, LED_PIN, COLOR_ORDER + NEO_KHZ800);

struct RGB { uint8_t r, g, b; };

// ---- your colours, true {R, G, B} ----
// (previous values had R and G swapped - same tuning, now in the right slots)
const RGB RAIN[] = {
  {0,     0, 180},   // dark blue
  {0,   130, 130},   // teal
  {0,    20,  80},   // light blue
  {180,   0, 255},   // purple
};
const RGB SUN_DARK_ORANGE  = {255,  20, 0};
const RGB SUN_LIGHT_ORANGE = {127,  25, 0};
const RGB SUN_YELLOW       = {255, 150, 0};

// ---- rain settings ----
const int   NUM_RAIN    = sizeof(RAIN) / sizeof(RAIN[0]);
const float DROP_CHANCE = 0.04;  // chance per pixel per frame of a new drop
const float DROP_FADE   = 0.97;  // 0.8 = short drops, 0.97 = long drops

// ---- sun settings ----
const float BEAM_SPEED  = 0.35;  // pixels per frame
const float BEAM_LENGTH = 10.0;  // length of the beam tail in pixels
const float SUN_GLOW    = 0.15;  // background glow (yellow at this level)

float level[NUM_PIXELS];         // drop brightness 0..1
uint8_t dropColour[NUM_PIXELS];  // index into RAIN[]
float beamPos = 0;
bool rainMode = true;
unsigned long lastSwitch = 0;

uint32_t colour(RGB c, float k) {               // colour scaled by k (0..1)
  return strip.Color(c.r * k, c.g * k, c.b * k);
}

RGB mix(RGB a, RGB b, float t) {                 // blend a -> b, t = 0..1
  return { (uint8_t)(a.r + (b.r - a.r) * t),
           (uint8_t)(a.g + (b.g - a.g) * t),
           (uint8_t)(a.b + (b.b - a.b) * t) };
}

void colourTest() {
  const RGB test[] = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}};
  const char* names[] = {"RED", "GREEN", "BLUE"};
  for (int t = 0; t < 3; t++) {
    Serial.printf("Colour test: strip should be %s\n", names[t]);
    strip.fill(colour(test[t], 1.0));
    strip.show();
    delay(1000);
  }
  strip.clear();
  strip.show();
}

void rain() {
  for (int i = 0; i < NUM_PIXELS; i++) {
    if (random(10000) < DROP_CHANCE * 10000) {   // new drop
      level[i] = 1.0;
      dropColour[i] = random(NUM_RAIN);
    }
    level[i] *= DROP_FADE;
    strip.setPixelColor(i, colour(RAIN[dropColour[i]], level[i]));
  }
}

void sun() {
  beamPos += BEAM_SPEED;
  if (beamPos > NUM_PIXELS + BEAM_LENGTH) beamPos = 0;   // restart at the top
  for (int i = 0; i < NUM_PIXELS; i++) {
    float d = beamPos - i;                       // distance behind the beam head
    uint32_t c = colour(SUN_YELLOW, SUN_GLOW);
    if (d >= -1 && d <= BEAM_LENGTH) {
      float k = d < 0 ? 1 + d : 1 - d / BEAM_LENGTH;   // soft front, fading tail
      // head light orange -> middle dark orange -> tail yellow (fades into yellow glow)
      RGB col = k > 0.5 ? mix(SUN_DARK_ORANGE, SUN_LIGHT_ORANGE, (k - 0.5) * 2)
                        : mix(SUN_YELLOW, SUN_DARK_ORANGE, k * 2);
      c = colour(col, max(k, SUN_GLOW));
    }
    strip.setPixelColor(i, c);
  }
}

void setup() {
  Serial.begin(115200);
  strip.begin();
  strip.setBrightness(BRIGHTNESS);
  randomSeed(esp_random());
  colourTest();
  Serial.println("Type r for rain, s for sun");
  lastSwitch = millis();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r') { rainMode = true;  lastSwitch = millis(); }
    if (c == 's') { rainMode = false; lastSwitch = millis(); beamPos = 0; }
  }
  if (MODE_SECONDS > 0 && millis() - lastSwitch > MODE_SECONDS * 1000UL) {
    rainMode = !rainMode;
    lastSwitch = millis();
    beamPos = 0;
  }

  if (rainMode) rain(); else sun();
  strip.show();
  delay(20);                                     // ~50 frames per second
}
