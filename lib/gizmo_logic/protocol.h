// Gizmo - message formats. THE one place they are defined (tables in code/README.md).
//
// All messages are plain text so they can be typed by hand in a serial monitor and read in debug prints.
//
//   Panel -> umbrella (ESP-NOW)   "P sun=45 zone=3 wind=1"    sun 0-100 %, zone 1-8, wind 0/1
//       Always the WHOLE state, sent on every change + once a second (heartbeat). A lost packet is fixed by the next
//       one, and the umbrella acts on CHANGES (e.g. wind 0 -> 1), so repeats never re-trigger anything.
//       wind = 1 from the candle being blown out until "WIND DONE" arrives (or the panel's timeout).
//   Umbrella -> panel (ESP-NOW)   "WIND RETURN"   ribs start going back to open (candle starts relighting)
//                                 "WIND DONE"     ribs back at open (candle fully lit, wind = 0)
//   Umbrella -> Bela (UART)       "SUN 45"  sun volume %   "RAIN 3"  zone 1-8 (1 = off)
//                                 "WIND"    thunder one-shot          "STOP"   silence everything
//
// Parsers are strict: anything malformed or out of range returns false and leaves *out untouched, so a garbled
// packet can never push a weird value into the animations. Trailing spaces / \r / \n are allowed (serial monitors
// add them). Inputs must be null-terminated: ESP-NOW payloads are not, so copy them into a buffer first.

#pragma once
#include <stdint.h>

const int MSG_MAX_LEN = 48;            // big enough for any message + null; use for buffers

struct PanelState {
  int  sun;                            // 0-100 %
  int  zone;                           // 1-8
  bool wind;                           // true while the wind sequence should run
};

// Writes "P sun=.. zone=.. wind=.." into buf. Returns the length, or 0 if the values are out of range or buf too small.
int  formatPanel(const PanelState &s, char *buf, int bufLen);
bool parsePanel(const char *text, PanelState *out);

enum UmbrellaMsg { UMSG_NONE, UMSG_WIND_RETURN, UMSG_WIND_DONE };
const char *const MSG_WIND_RETURN = "WIND RETURN";
const char *const MSG_WIND_DONE   = "WIND DONE";
UmbrellaMsg parseUmbrellaMsg(const char *text);   // UMSG_NONE for anything else

enum BelaCmd { BELA_SUN, BELA_RAIN, BELA_WIND, BELA_STOP };
struct BelaMsg {
  BelaCmd cmd;
  int     value;                       // SUN: 0-100, RAIN: 1-8, WIND / STOP: 0 (unused)
};
int  formatBela(const BelaMsg &m, char *buf, int bufLen);   // includes no newline; the sender adds "\n"
bool parseBela(const char *text, BelaMsg *out);

// Link watchdog (both ESPs): true if nothing has arrived for longer than timeoutMs. now - last is wrap-safe.
bool linkLost(uint32_t now, uint32_t lastMsgMs, uint32_t timeoutMs);
