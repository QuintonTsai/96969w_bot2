#pragma once

#include <cstdint>

// claw driver control, in src/claw.cpp
// two pistons: ADI port A opens/closes the claw, ADI port B raises/lowers it

// open (false) or close (true) the claw from auton; doesn't bump the lift like R1 does
void claw_set_closed(bool closed);

// whether the claw is closed (or was last told to close)
bool claw_is_closed();

// raise (true) or lower (false) the claw from auton
void claw_set_raised(bool raised);

// for auton, while driving through a stack: wait until the distance sensor (port 7) sees a pin in the claw
// (CLAW_PIN_MIN_MM to CLAW_PIN_MAX_MM), then close the claw. Waits at most timeout ms, then closes it anyway
// returns true if it saw the pin, false if it timed out. Start the drive first; the drive keeps going meanwhile:
// driveTo(48, 113, 1000); claw_grab_pin(1000); chassis.waitUntilDone();
bool claw_grab_pin(uint32_t timeout);

// call every opcontrol loop: tap R1 to open/close the claw (after closing, backing the robot up bumps the lift up a little), X raises it, A lowers it
void claw_update();
