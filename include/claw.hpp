#pragma once

// claw driver control, in src/claw.cpp
// two pistons: ADI port A opens/closes the claw, ADI port B raises/lowers it

// open (false) or close (true) the claw from auton; doesn't bump the lift like R1 does
void claw_set_closed(bool closed);

// whether the claw is closed (or was last told to close)
bool claw_is_closed();

// raise (true) or lower (false) the claw from auton
void claw_set_raised(bool raised);

// call every opcontrol loop: tap R1 to open/close the claw (after closing, backing the robot up bumps the lift up a little), X raises it, A lowers it
void claw_update();
