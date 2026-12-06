// Gizmo - BELA (Gem Stereo on PocketBeagle 2): plays the umbrella's sounds.
//
// The umbrella ESP sends one text line per change over UART4 (/dev/ttyS4, 115200), see protocol.h:
//   SUN 45   sun sound volume 0-100 %       RAIN 3   rain zone 1-8 (1 = off)
//   WIND     thunder one-shot, on top        STOP     fade everything out
//
// Sounds (put the .wav files in this project's folder):
//   sun.wav                       looped, volume = sun %
//   30.wav 60.wav 90.wav 120.wav  looped, one at a time: zone 2/8 -> 30, 3/7 -> 60, 4/6 -> 90, 5 -> 120
//                                 (crossfaded when the zone changes, so there's no jump)
//   rain_umbrella.wav             rain on umbrella fabric: a continuous bed LAYERED under the zone rain whenever
//                                 it rains, louder towards zone 5 (BED_LEVEL), fading in/out with the rain
//   thunder_wind.wav              once per WIND, layered over whatever is playing
// A missing file just prints a warning and stays silent, so the rest still works.
//
// How it's split up:
//   - an auxiliary task (NOT render()) reads the UART, because reading can block and render() must never wait.
//     It only updates four atomic numbers: sun %, zone, wind count, stop count.
//   - render() reads those numbers once per block and mixes the sounds, with smoothed gains so nothing clicks.
// Repeated values change nothing (the umbrella re-sends its state every 5 s), so sounds never restart by accident.
//
// Each file can be any sample rate: it's resampled on the fly (linear interpolation) to the Gem's rate.

#include <Bela.h>
#include <libraries/AudioFile/AudioFile.h>
#include <libraries/sndfile/sndfile.h>   // Bela's path for libsndfile (plain <sndfile.h> is deprecated)
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <vector>
#include "protocol.h"                  // copied from code/lib/gizmo_logic - the ONE definition of the messages

// ================= SETTINGS =================
const char *UART_DEV  = "/dev/ttyS4";  // UART4 on P1.20 (TX) / P2.20 (RX), enabled by bela/PB2-UART4.dtso
const char *SUN_FILE  = "sun.wav";
const char *RAIN_FILES[4] = {"30.wav", "60.wav", "90.wav", "120.wav"};
const char *WIND_FILE = "thunder_wind.wav";
const char *RAIN_BED_FILE = "rain_umbrella.wav";

const float MASTER_GAIN = 0.8f;        // overall level (headphone out; there is no speaker amp on the Gem)
const float SUN_GAIN    = 1.0f;        // per-sound balance: change these to mix the layers
const float RAIN_GAIN   = 1.0f;
const float WIND_GAIN   = 1.0f;
const float RAIN_BED_GAIN = 0.7f;      // the umbrella-rain bed under the zone rain
// Bed loudness per zone (index = zone): follows the rain intensity, softest at 2/8, loudest at 5. 1 = no rain.
const float BED_LEVEL[9] = {0, 0, 0.5f, 0.7f, 0.85f, 1.0f, 0.85f, 0.7f, 0.5f};
const float LOOP_EDGE_S = 0.03f;       // looped files fade in/out over this at their ends, so the loop point can't click
const float VOL_FADE_S  = 0.05f;       // sun volume changes glide over this (stops zipper noise)
const float XFADE_S     = 1.5f;        // rain crossfade when the zone changes
const float STOP_FADE_S = 1.0f;        // STOP fades everything out over this

// ================= SOUNDS =================
struct Sound {
  std::vector<std::vector<float>> ch;  // ch[channel][frame]
  float rate = 0;                      // the file's own sample rate
  size_t frames() const { return ch.empty() ? 0 : ch[0].size(); }
  bool ok() const { return frames() > 0; }
};

static Sound sunSound, rainSound[4], windSound, rainBedSound;

// Short fade at both ends of a looped sound: where the end joins the start there's then a tiny dip, never a click.
static void fadeEdges(Sound &s, float seconds) {
  size_t n = s.frames(), e = (size_t)(seconds * s.rate);
  if (n < 2 * e || e == 0) return;
  for (auto &d : s.ch)
    for (size_t i = 0; i < e; i++) { float g = (float)i / e; d[i] *= g; d[n - 1 - i] *= g; }
}

static bool loadSound(Sound &s, const char *file) {
  SF_INFO info; memset(&info, 0, sizeof info);
  SNDFILE *f = sf_open(file, SFM_READ, &info);           // only to read the file's sample rate
  if (!f) { printf("WARNING: can't open %s - that sound stays silent\n", file); return false; }
  sf_close(f);
  s.ch = AudioFileUtilities::load(file);                 // the samples, one vector per channel
  s.rate = (float)info.samplerate;
  printf("loaded %-18s %d ch, %.0f Hz, %.1f s\n", file, (int)s.ch.size(), s.rate, s.frames() / s.rate);
  return s.ok();
}

// ================= PLAYERS =================
// One playhead into a Sound: fractional position (for resampling), a gain that glides to its target.
struct Player {
  const Sound *s = nullptr;
  double pos = 0, step = 1;            // step = file rate / audio rate
  bool loop = true, playing = false;
  float gain = 0, target = 0, k = 0;   // k = glide speed (per sample)

  void start(const Sound *snd, bool looped, float audioRate) {
    s = snd; loop = looped; pos = 0;
    playing = snd && snd->ok();
    step = playing ? snd->rate / audioRate : 1;
  }
  // Linear interpolation between neighbouring frames; mono files feed both outputs.
  float sample(int c) const {
    const std::vector<float> &d = s->ch[c < (int)s->ch.size() ? c : (int)s->ch.size() - 1];
    size_t n = d.size(), i = (size_t)pos;
    size_t j = i + 1 < n ? i + 1 : (loop ? 0 : i);
    float t = (float)(pos - (double)i);
    return d[i] + (d[j] - d[i]) * t;
  }
  void advance() {
    pos += step;
    if (pos >= (double)s->frames()) {
      if (loop) pos -= (double)s->frames();
      else playing = false;            // one-shot finished
    }
  }
};

// glide coefficient for a time constant in seconds: gain moves ~63 % of the way in that time
static float glide(float seconds, float rate) { return 1.0f - expf(-1.0f / (seconds * rate)); }

static Player sun, rainA, rainB, wind, rainBed;
static Player *rainNow = &rainA, *rainOld = &rainB;      // crossfade: new zone fades in on rainNow
static int    rainFile = -1;                             // which of the 4 rain files is playing (-1 none)

// Zone -> rain file: 2/8 -> 30, 3/7 -> 60, 4/6 -> 90, 5 -> 120 (same table as the brief). 1 = off.
static int rainFileForZone(int z) {
  static const int F[9] = {-1, -1, 0, 1, 2, 3, 2, 1, 0};
  return (z >= 1 && z <= 8) ? F[z] : -1;
}

// ================= UART (auxiliary task) =================
// What the umbrella last asked for. Written by the UART task, read by render().
static std::atomic<int> wantSun{0}, wantZone{1}, windCount{0}, stopCount{0};
static int uart = -1;
static AuxiliaryTask uartTask;

static void handleLine(const char *line) {
  BelaMsg m;
  if (!parseBela(line, &m)) { if (line[0]) printf("RX ignored: %s\n", line); return; }
  printf("RX %s\n", line);
  switch (m.cmd) {
    case BELA_SUN:  wantSun = m.value; break;
    case BELA_RAIN: wantZone = m.value; break;
    case BELA_WIND: windCount++; break;
    case BELA_STOP: wantSun = 0; wantZone = 1; stopCount++; break;   // silence; later SUN/RAIN bring it back
  }
}

// Runs for the whole program in its own thread. read() waits up to 0.2 s (VTIME) so it can notice the stop.
static void uartLoop(void *) {
  char buf[64], line[MSG_MAX_LEN];
  int len = 0;
  while (!Bela_stopRequested()) {
    int n = read(uart, buf, sizeof buf);
    for (int i = 0; i < n; i++) {
      char c = buf[i];
      if (c == '\n' || c == '\r') { line[len] = '\0'; handleLine(line); len = 0; }
      else if (len < MSG_MAX_LEN - 1) line[len++] = c;
      else len = 0;                                      // too long to be ours: throw the line away
    }
  }
}

static bool openUart() {
  uart = open(UART_DEV, O_RDWR | O_NOCTTY);
  if (uart < 0) { printf("WARNING: can't open %s - no messages from the umbrella\n", UART_DEV); return false; }
  termios t; tcgetattr(uart, &t);
  cfmakeraw(&t);                                         // bytes as they are: no echo, no line editing
  cfsetispeed(&t, B115200); cfsetospeed(&t, B115200);
  t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 2;                   // read() returns after 0.2 s even with no data
  tcsetattr(uart, TCSANOW, &t);
  tcflush(uart, TCIFLUSH);
  return true;
}

// ================= BELA =================
bool setup(BelaContext *context, void *) {
  float fs = context->audioSampleRate;
  printf("Gizmo Bela: audio %.0f Hz, %d outputs\n", fs, (int)context->audioOutChannels);
  loadSound(sunSound, SUN_FILE);
  for (int i = 0; i < 4; i++) loadSound(rainSound[i], RAIN_FILES[i]);
  loadSound(windSound, WIND_FILE);
  loadSound(rainBedSound, RAIN_BED_FILE);
  fadeEdges(sunSound, LOOP_EDGE_S);
  for (auto &r : rainSound) fadeEdges(r, LOOP_EDGE_S);
  fadeEdges(rainBedSound, LOOP_EDGE_S);

  sun.start(&sunSound, true, fs);                        // the sun loop always runs; its gain is the volume
  sun.k = glide(VOL_FADE_S, fs);
  rainA.k = rainB.k = glide(XFADE_S / 4, fs);            // ~98 % faded over XFADE_S
  wind.k = glide(VOL_FADE_S, fs);
  rainBed.start(&rainBedSound, true, fs);                // the bed always runs; its gain follows the rain
  rainBed.k = glide(XFADE_S / 4, fs);

  if (openUart()) {
    uartTask = Bela_createAuxiliaryTask(uartLoop, 50, "gizmo-uart");
    Bela_scheduleAuxiliaryTask(uartTask);
  }
  printf("ready - waiting for SUN / RAIN / WIND / STOP from the umbrella\n");
  return true;
}

void render(BelaContext *context, void *) {
  float fs = context->audioSampleRate;

  // ---- once per block: follow what the umbrella asked for ----
  static int lastWind = 0, lastStop = 0;
  sun.target = SUN_GAIN * wantSun / 100.0f;

  int zone = wantZone;
  rainBed.target = RAIN_BED_GAIN * ((zone >= 1 && zone <= 8) ? BED_LEVEL[zone] : 0);   // layered rain bed

  int f = rainFileForZone(zone);
  if (f != rainFile) {                                   // new rain file (zone 2 -> 8 is the same file: no change)
    std::swap(rainNow, rainOld);                         // the old one fades out...
    rainOld->target = 0;
    if (f >= 0) { rainNow->start(&rainSound[f], true, fs); rainNow->gain = 0; rainNow->target = RAIN_GAIN; }
    else        { rainNow->playing = false; }            // ...and nothing new comes in for zone 1
    rainFile = f;
  }

  int w = windCount;
  if (w != lastWind) { lastWind = w; wind.start(&windSound, false, fs); wind.gain = wind.target = WIND_GAIN; }

  int st = stopCount;
  if (st != lastStop) {                                  // STOP: everything glides out over STOP_FADE_S
    lastStop = st;
    float k = glide(STOP_FADE_S / 4, fs);
    wind.target = 0; wind.k = k;
    rainNow->target = rainOld->target = 0;
  } else if (wind.playing && wind.target > 0) wind.k = glide(VOL_FADE_S, fs);

  // ---- per sample: mix ----
  Player *players[5] = {&sun, rainNow, rainOld, &wind, &rainBed};
  int outs = context->audioOutChannels < 2 ? context->audioOutChannels : 2;
  for (unsigned int n = 0; n < context->audioFrames; n++) {
    float mix[2] = {0, 0};
    for (Player *p : players) {
      p->gain += (p->target - p->gain) * p->k;
      if (!p->playing) continue;
      if (p->gain > 1e-5f) for (int c = 0; c < 2; c++) mix[c] += p->sample(c) * p->gain;
      p->advance();
      // faded out: stop for good (not the sun or the bed - those loops always run, only their gain changes)
      if (p != &sun && p != &rainBed && p->target == 0 && p->gain < 1e-5f) p->playing = false;
    }
    for (int c = 0; c < outs; c++) {
      float v = mix[c] * MASTER_GAIN;
      audioWrite(context, n, c, v > 1 ? 1 : v < -1 ? -1 : v);   // clip rather than wrap if layers add up loud
    }
  }
}

void cleanup(BelaContext *, void *) {
  if (uart >= 0) close(uart);
}
