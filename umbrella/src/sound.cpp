// Gizmo umbrella - sound. See sound.h.
#include <Arduino.h>
#include "sound.h"
#include "protocol.h"

static const int      BELA_TX_PIN = 43;     // -> Bela P2.20 (UART4 RXD)
static const int      BELA_RX_PIN = 44;     // <- Bela P1.20 (UART4 TXD), not used yet
static const int      SUN_STEP    = 2;      // only send a new sun volume when it moves this many %
static const uint32_t RESEND_MS   = 5000;   // re-send the current state this often (silently), so a Bela that
                                            // starts after the ESP still catches up. The Bela ignores repeats

static HardwareSerial &bela = Serial1;      // Serial = USB; Serial1 is free and can use any pins on the S3

static bool     silent = true;              // true after STOP (nothing playing)
static int      sentSun = -1, sentZone = -1;
static uint32_t lastResend = 0;

static void send(BelaCmd cmd, int value, bool echo) {
  char msg[MSG_MAX_LEN];
  if (!formatBela({cmd, value}, msg, sizeof msg)) return;   // out of range: never send a bad line
  bela.println(msg);                                         // the Bela reads one line per message
  if (echo) Serial.printf("BELA %s\n", msg);
}

void soundBegin() {
  bela.begin(115200, SERIAL_8N1, BELA_RX_PIN, BELA_TX_PIN);
  send(BELA_STOP, 0, true);                                  // start from silence, whatever the Bela was doing
}

void soundUpdate(Weather w, bool sunOn, int sunPct, int zone, uint32_t now) {
  if (w == WEATHER_IDLE) {                                   // nothing showing -> nothing playing
    if (!silent) { send(BELA_STOP, 0, true); silent = true; sentSun = -1; sentZone = -1; }
    if (now - lastResend > RESEND_MS) { lastResend = now; send(BELA_STOP, 0, false); }
    return;
  }
  int vol = sunOn ? sunPct : 0;                              // sun sound only while the sun is "active", like the LEDs
  bool sunChanged = sentSun < 0 || abs(vol - sentSun) >= SUN_STEP || (vol == 0) != (sentSun == 0);
  if (sunChanged)       { send(BELA_SUN, vol, true);   sentSun = vol; }
  if (zone != sentZone) { send(BELA_RAIN, zone, true); sentZone = zone; }
  silent = false;
  if (now - lastResend > RESEND_MS) {                        // quiet re-send of the whole state
    lastResend = now;
    send(BELA_SUN, sentSun, false);
    send(BELA_RAIN, sentZone, false);
  }
}

void soundWind() { send(BELA_WIND, 0, true); }

void soundPrintStatus() {
  if (silent) Serial.println("sound: silent (STOP)");
  else        Serial.printf("sound: SUN %d  RAIN %d\n", sentSun, sentZone);
}
