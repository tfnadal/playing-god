// Gizmo umbrella - motor: DRV8874 + 25GA370 1:262 gearmotor with Hall encoder, driving the 8 mm lead screw.
// Positions are s = nut travel DOWN from fully folded, in mm (0 = folded, 22.28 = open, 34.24 = inside-out).
// main.cpp says where to go; this file gets there safely and never blocks.
#pragma once
#include <stdint.h>

void  motorBegin();
void  motorUpdate(uint32_t now);           // call every loop: runs homing / moves and all the safety checks

void  motorHome(uint32_t now);             // drive slowly up until it stalls at folded -> s = 0, then back off to the soft limit
bool  motorGoTo(float s, uint32_t now);    // move to s (mm), clamped to the soft limits. false if not homed or in error
void  motorJog(float mm, uint32_t now);    // relative move, slow, NO soft limits (works before homing; stall-protected)
void  motorStop(const char *why);          // stop now and sleep the driver (the lead screw holds position)

bool  motorHomed();
bool  motorBusy();                         // homing or moving
bool  motorAtTarget();                     // stopped at the last target, no error
bool  motorError();                        // a stall / fault / timeout stopped it. Cleared by the next command
float motorPos();                          // current s in mm
void  motorPrintStatus();
