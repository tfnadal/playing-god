// Gizmo umbrella - motor: DRV8874 + 25GA370 1:262 gearmotor with Hall encoder, driving the 8 mm lead screw.
//
// Limits are set BY HAND, not by stalling into the end stops (a friction stall mid-stroke looks exactly like an end
// stop to the encoder, so automatic homing can't be trusted):
//   hold UP / DOWN arrow to jog -> "h" at folded (this becomes 0) -> "o" at open -> "u" at inside-out.
// Open and inside-out are saved in flash (relative to folded), so normally only "h" is ever needed again.
// The position is also saved every time the motor stops, so after a power cycle it carries on where it was
// (the self-locking lead screw holds the canopy with the power off).
#pragma once
#include <stdint.h>

enum NamedPos { POS_FOLDED, POS_OPEN, POS_INSIDE };

void  motorBegin();                        // pins + loads the saved positions from flash
void  motorUpdate(uint32_t now);           // call every loop: runs moves and all the safety checks

void  motorJog(int dir, uint32_t now);     // +1 down / -1 up. Keeps running until motorStop(). No limits (that's how
                                           // you find them); the FAULT stop and timeout still apply
void  motorSetHere(NamedPos p);            // save the current position as folded (sets 0), open or inside-out
bool  motorGoTo(NamedPos p, uint32_t now, bool gentle = false);   // false if not set up yet ("h" first).
                                           // gentle = JOG_PCT all the way (for getting out of trouble)
bool  motorGoToMm(float s, uint32_t now);  // s = mm down from folded, kept between folded and inside-out
void  motorStop(const char *why);          // stop now and sleep the driver (the lead screw holds the canopy)

bool  motorHomed();                        // folded position known (set with "h", or restored after a clean stop)
bool  motorBusy();                         // moving or jogging
bool  motorAtTarget();                     // stopped at the last target, no error
bool  motorError();                        // a fault / timeout / runaway stopped it. Cleared by the next command
float motorPos();                          // current s in mm (approximate: counts -> mm from STROKE_COUNTS)
void  motorPrintStatus();
