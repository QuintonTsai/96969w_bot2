#pragma once

// lift driver control, in src/lift.cpp

// call once in initialize(): sets the lift to hold so it doesn't sag under load when released, and zeroes it
// the lift must be all the way down when the program starts
void lift_init();

// set the lift's current position as the bottom (the down limit); only call it with the lift all the way down
void lift_zero();

// for auton: drive the lift down until the motor stops turning, then take that as the bottom (zero) and hold it there
// waits until it's done (normally well under a second, at most LIFT_HOME_TIMEOUT); returns false if it timed out
// without stopping, in which case the zero is left alone
bool lift_home();

// raise the lift a little off the bottom (LIFT_BUMP_HEIGHT) so the claw pin doesn't scrape the ground
// does nothing if the lift is already higher than that; pressing L1 or L2 cancels it
void lift_bump();

// place the pin in the claw on a stack: lowers the lift, opens the claw when the lift briefly gets stuck (the pin
// landing on the stack), then keeps going to the bottom and zeroes it there like lift_home()
// waits until it's done; returns true if the claw opened and the lift made it to the bottom, false if it timed out
// (the lift never got stuck, so the claw stays closed) or was cancelled. In driver control B runs it
bool lift_place_pin();

// call every opcontrol loop: tap B to run lift_place_pin() in the background (tap B again, L1 or L2 cancels it),
// tap UP to send the lift to LIFT_UP_BUTTON_HEIGHT (18 deg), L2 drives the lift up until the up limit, L1 drives it down until the down limit, slowing down near the bottom (and slowly past it, in case the encoder reset with the lift raised), neither (or both) holds it
void lift_update();
