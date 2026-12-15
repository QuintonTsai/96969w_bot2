#pragma once

#include <cstdint>

// lift driver control, in src/lift.cpp

// call once in initialize(): sets the lift to hold so it doesn't sag under load when released, and zeroes it
// the lift must be all the way down when the program starts
void lift_init();

// where the lift is, in rotation sensor degrees from the bottom (the top is about 145)
double lift_position();

// set the lift's current position as the bottom (the down limit); only call it with the lift all the way down
void lift_zero();

// for auton: drive the lift down until it presses the bottom limit switch (port C), zero it there and hold it there
// waits until it's done (normally well under a second, at most LIFT_HOME_TIMEOUT); returns false if it timed out
// without reaching the switch, in which case the zero is left alone
bool lift_home();

// move the lift up (positive) or down (negative) by this many sensor degrees from where it is; without a timeout it
// doesn't wait, so the next lines run while it moves. Use it in auton instead of lift_mg.move_relative()
// timeout: wait until it gets there or this many ms have passed (then it keeps going in the background); leave it
// out (0) to not wait at all
// max_speed: the most power it raises / lowers with, up to 127; it still slows down near the target
void lift_move_by(double degrees, uint32_t timeout = 0, int max_speed = 100);

// raise the lift a little off the bottom (LIFT_BUMP_HEIGHT) so the claw pin doesn't scrape the ground
// does nothing if the lift is already higher than that; pressing L1 or L2 cancels it
void lift_bump();

// place the pin in the claw on a stack: lowers the lift, opens the claw when the lift briefly gets stuck (the pin
// landing on the stack), then keeps going to the bottom and zeroes it there like lift_home()
// waits until it's done; returns true if the claw opened and the lift made it to the bottom, false if it timed out
// (the lift never got stuck, so the claw stays closed) or was cancelled. B in driver control does the same up to
// opening the claw, then raises the lift a little instead of going to the bottom
bool lift_place_pin();

// call every opcontrol loop: tap B to place the pin and raise the lift a little in the background (tap B again, L1 or L2 cancels it),
// tap UP to lower the lift to the bottom, zero it, then raise it to LIFT_UP_BUTTON_HEIGHT (B, L1 or L2 cancels it), L2 drives the lift up until the up limit, L1 drives it down until the bottom limit switch (slowly past the down limit, in case the sensor was zeroed with the lift raised), neither (or both) holds it
void lift_update();
