// Gizmo - ESP-NOW link. See gizmo_link.h.
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>
#include "gizmo_link.h"

// ================= SETTINGS =================
static const uint8_t CHANNEL     = 1;      // both boards must use the same channel (1, 6 or 11 are the usual ones)
static const int     LINK_REPEATS = 3;     // one-off messages are sent this many times (no acks on broadcast)
// All zeros = accept from anyone. Or put the other board's MAC here (printed at its boot) to ignore everyone else.
static const uint8_t LINK_PEER_MAC[6] = {0, 0, 0, 0, 0, 0};

static const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ================= RECEIVE QUEUE =================
// The receive callback runs in the Wi-Fi task, not in loop(). It only copies the bytes into a small ring buffer;
// loop() takes them out with linkReceive(). A spinlock keeps the two from touching the buffer at the same time.
static const int SLOTS = 8, SLOT_LEN = 64;
static char     q[SLOTS][SLOT_LEN];
static volatile int qHead = 0, qTail = 0;      // head = next to write, tail = next to read
static volatile uint32_t rxCount = 0, dropCount = 0;
static portMUX_TYPE qLock = portMUX_INITIALIZER_UNLOCKED;

static bool peerAllowed(const uint8_t *mac) {
  static const uint8_t ZERO[6] = {0};
  if (memcmp(LINK_PEER_MAC, ZERO, 6) == 0) return true;
  return mac && memcmp(mac, LINK_PEER_MAC, 6) == 0;
}

static void store(const uint8_t *mac, const uint8_t *data, int len) {
  if (!peerAllowed(mac)) return;
  portENTER_CRITICAL(&qLock);
  int next = (qHead + 1) % SLOTS;
  if (len <= 0 || len >= SLOT_LEN || next == qTail) {   // too long to be ours, or queue full: drop it
    dropCount = dropCount + 1;
  } else {
    memcpy(q[qHead], data, len);
    q[qHead][len] = '\0';                               // ESP-NOW data isn't null-terminated
    qHead = next;
    rxCount = rxCount + 1;
  }
  portEXIT_CRITICAL(&qLock);
}

// The callback's signature changed in Arduino core 3 (ESP-IDF 5). Pinned platform 6.12.0 = core 2, but both work.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) { store(info->src_addr, data, len); }
#else
static void onRecv(const uint8_t *mac, const uint8_t *data, int len) { store(mac, data, len); }
#endif

// ================= PUBLIC =================
bool linkBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);                        // no power saving: lower, steadier latency
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  Serial.printf("link: this board's MAC is %s, channel %d\n", WiFi.macAddress().c_str(), CHANNEL);
  if (esp_now_init() != ESP_OK) { Serial.println("link: ESP-NOW init FAILED"); return false; }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = CHANNEL;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) { Serial.println("link: adding the broadcast peer FAILED"); return false; }
  esp_now_register_recv_cb(onRecv);
  return true;
}

void linkSend(const char *msg) {
  size_t n = strlen(msg);
  if (n == 0 || n >= SLOT_LEN) return;                  // the other side would drop it anyway
  esp_now_send(BROADCAST, (const uint8_t *)msg, n);
}

void linkSendRepeat(const char *msg) {
  for (int i = 0; i < LINK_REPEATS; i++) { linkSend(msg); delay(5); }   // tiny gap so they don't go out as one burst
}

bool linkReceive(char *out, int outLen) {
  bool got = false;
  portENTER_CRITICAL(&qLock);
  if (qTail != qHead) {
    strncpy(out, q[qTail], outLen - 1);
    out[outLen - 1] = '\0';
    qTail = (qTail + 1) % SLOTS;
    got = true;
  }
  portEXIT_CRITICAL(&qLock);
  return got;
}

uint32_t linkRxCount()   { return rxCount; }
uint32_t linkDropCount() { return dropCount; }
