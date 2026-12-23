#pragma once

#include <cstdint>

// lift driver control, in src/lift.cpp

// call once in initialize(): sets the lift to hold so it doesn't sag under load when released, and zeroes it
// the lift must be all the way down when the program starts
void lift_init();

// call at the start of opcontrol(): if auton was cut off partway through lift_place_pin() (or a lift_move_by() was still
// going), its leftover state would keep lift_update() from ever driving the lift; this clears it and holds the lift
void lift_driver_start();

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
// (the lift never got stuck, so the claw stays closed) or was cancelled
bool lift_place_pin();
// the same, but lowers with this motor power the whole way down (negative; the normal one uses -65 until the pin lands,
// then -80). Closer to 0 lands softer, but too close and the bands stop the lift in mid-air and it drops the pin early
bool lift_place_pin(int speed);

// call every opcontrol loop: tap B to let the lift coast down and open the claw once the stack stops it (tap B again, L1 or L2 stops it; if it reaches the bottom the claw stays closed and it goes to idle), then back the robot away to drop the lift to the bottom and raise it to idle like RIGHT does,
// tap RIGHT to lower the lift to the bottom, zero it, then raise it to LIFT_RIGHT_HEIGHT (B, L1 or L2 cancels it), UP does the same but raises to LIFT_UP_HEIGHT, Y does the same but raises to LIFT_Y_HEIGHT and also toggles the active rollers (if the lift is already within LIFT_Y_NEAR of LIFT_Y_HEIGHT, Y only toggles the rollers), L2 drives the lift up until the up limit, L1 drives it down until the bottom limit switch (slowly past the down limit, in case the sensor was zeroed with the lift raised), neither (or both) holds it
void lift_update();
