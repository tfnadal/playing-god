// Gizmo umbrella - motor: DRV8874 + 25GA370 1:262 gearmotor with Hall encoder, driving the 8 mm lead screw.
//
// Every run works like holding an arrow key: constant power (RUN_PCT) with a soft start. The ENDS are found by the
// encoder: when the count stops changing, the ribs have reached an end stop. Only "open" is a saved position.
//   folded     = run UP until the encoder stops -> the count is reset to 0 there (so "h" homes it)
//   inside-out = run DOWN until the encoder stops
//   open       = run until the count reaches the saved open position (set once with "o")
// The position is also saved every time the motor stops, so after a power cycle it carries on where it was
// (the self-locking lead screw holds the canopy with the power off).
#pragma once
#include <stdint.h>

enum NamedPos { POS_FOLDED, POS_OPEN, POS_INSIDE };

void  motorBegin();                        // pins + loads the saved open position / last position from flash
void  motorUpdate(uint32_t now);           // call every loop: runs the motor, finds the ends, safety checks

void  motorJog(int dir, uint32_t now);     // +1 down / -1 up, until motorStop() (arrow keys). No end detection
bool  motorGoTo(NamedPos p, uint32_t now); // run to folded / open / inside-out. false if open isn't possible yet
void  motorSetOpenHere();                  // "o": save the current position as open
void  motorSetFoldedHere();                // "z": call this position folded (0) by hand, without running
void  motorStop(const char *why);          // stop now and sleep the driver (the lead screw holds the canopy)

bool  motorHomed();                        // folded (0) known: found by running to it, set with "z", or restored
bool  motorBusy();                         // running or jogging
bool  motorAtTarget();                     // the last motorGoTo finished (reached its end / open), no error
bool  motorError();                        // a fault / timeout stopped it. Cleared by the next command
float motorPos();                          // current s in mm (approximate)
void  motorPrintStatus();
