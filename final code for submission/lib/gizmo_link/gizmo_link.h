// Gizmo - ESP-NOW link, shared by the panel and the umbrella. Carries the plain-text messages from protocol.h.
//
// Both boards BROADCAST on a fixed Wi-Fi channel: no router and no MAC addresses to copy between boards. Every
// message that arrives is checked by the protocol parsers, so anything that isn't exactly our format is ignored.
// If other ESP-NOW projects nearby ever cause trouble, set LINK_PEER_MAC in gizmo_link.cpp to the other board's
// MAC (printed at boot) and only that board is listened to.
#pragma once
#include <stdint.h>

bool     linkBegin();                         // Wi-Fi + ESP-NOW on. Prints this board's MAC. false if it failed
void     linkSend(const char *msg);           // broadcast one message (no newline needed). Lost packets are possible:
                                              // the panel's heartbeat and the umbrella's repeats cover that
void     linkSendRepeat(const char *msg);     // send LINK_REPEATS times, for one-off events (WIND RETURN / DONE)
bool     linkReceive(char *out, int outLen);  // next received message as a null-terminated string; false if none
uint32_t linkRxCount();                       // messages received so far (for status lines)
uint32_t linkDropCount();                     // messages dropped because the queue was full or too long
