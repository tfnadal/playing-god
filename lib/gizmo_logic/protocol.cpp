// Gizmo - message build/parse. See protocol.h for the formats.
#include "protocol.h"
#include <stdio.h>
#include <string.h>

// ---- small parsing helpers: each moves p forward only on success ----

// Matches an exact piece of text, e.g. "sun=".
static bool eat(const char *&p, const char *word) {
  size_t n = strlen(word);
  if (strncmp(p, word, n) != 0) return false;
  p += n;
  return true;
}

// Reads a plain unsigned number (no sign, no spaces - our messages are machine-made) and checks its range.
// Stops after 4 digits: nothing valid is that long, and it means a long garbage number can't overflow.
static bool eatInt(const char *&p, int lo, int hi, int &out) {
  if (*p < '0' || *p > '9') return false;
  long v = 0;
  int digits = 0;
  while (*p >= '0' && *p <= '9') {
    if (++digits > 4) return false;
    v = v * 10 + (*p - '0');
    p++;
  }
  if (v < lo || v > hi) return false;
  out = (int)v;
  return true;
}

// True if only whitespace is left (serial monitors add \r\n, people add spaces).
static bool atEnd(const char *p) {
  while (*p == ' ' || *p == '\r' || *p == '\n' || *p == '\t') p++;
  return *p == '\0';
}

// ---- panel -> umbrella ----

int formatPanel(const PanelState &s, char *buf, int bufLen) {
  if (!buf || bufLen <= 0) return 0;
  if (s.sun < 0 || s.sun > 100 || s.zone < 1 || s.zone > 8) { buf[0] = '\0'; return 0; }
  int n = snprintf(buf, bufLen, "P sun=%d zone=%d wind=%d", s.sun, s.zone, s.wind ? 1 : 0);
  if (n < 0 || n >= bufLen) { buf[0] = '\0'; return 0; }   // didn't fit: send nothing rather than half a message
  return n;
}

bool parsePanel(const char *text, PanelState *out) {
  if (!text || !out) return false;
  const char *p = text;
  int sun, zone, wind;
  // Fields must come in this exact order - the panel always writes them this way.
  if (!eat(p, "P sun=") || !eatInt(p, 0, 100, sun)) return false;
  if (!eat(p, " zone=") || !eatInt(p, 1, 8, zone))  return false;
  if (!eat(p, " wind=") || !eatInt(p, 0, 1, wind))  return false;
  if (!atEnd(p)) return false;
  out->sun = sun; out->zone = zone; out->wind = wind == 1;   // only written once everything checked out
  return true;
}

// ---- umbrella -> panel ----

UmbrellaMsg parseUmbrellaMsg(const char *text) {
  if (!text) return UMSG_NONE;
  const char *p = text;
  if (eat(p, MSG_WIND_RETURN) && atEnd(p)) return UMSG_WIND_RETURN;
  p = text;
  if (eat(p, MSG_WIND_DONE) && atEnd(p))   return UMSG_WIND_DONE;
  return UMSG_NONE;
}

// ---- umbrella -> Bela ----

int formatBela(const BelaMsg &m, char *buf, int bufLen) {
  if (!buf || bufLen <= 0) return 0;
  int n = -1;
  switch (m.cmd) {
    case BELA_SUN:  if (m.value >= 0 && m.value <= 100) n = snprintf(buf, bufLen, "SUN %d", m.value); break;
    case BELA_RAIN: if (m.value >= 1 && m.value <= 8)   n = snprintf(buf, bufLen, "RAIN %d", m.value); break;
    case BELA_WIND: n = snprintf(buf, bufLen, "WIND"); break;
    case BELA_STOP: n = snprintf(buf, bufLen, "STOP"); break;
  }
  if (n < 0 || n >= bufLen) { buf[0] = '\0'; return 0; }
  return n;
}

bool parseBela(const char *text, BelaMsg *out) {
  if (!text || !out) return false;
  const char *p = text;
  int v;
  // "SUN " and "RAIN " include the space so "SUNNY 5" or "SUN5" don't match.
  if (eat(p, "SUN "))  { if (!eatInt(p, 0, 100, v) || !atEnd(p)) return false; *out = {BELA_SUN, v};  return true; }
  p = text;
  if (eat(p, "RAIN ")) { if (!eatInt(p, 1, 8, v)   || !atEnd(p)) return false; *out = {BELA_RAIN, v}; return true; }
  p = text;
  if (eat(p, "WIND") && atEnd(p)) { *out = {BELA_WIND, 0}; return true; }
  p = text;
  if (eat(p, "STOP") && atEnd(p)) { *out = {BELA_STOP, 0}; return true; }
  return false;
}

// ---- link ----

bool linkLost(uint32_t now, uint32_t lastMsgMs, uint32_t timeoutMs) { return now - lastMsgMs > timeoutMs; }
