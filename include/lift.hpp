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

// call every opcontrol loop: L2 drives the lift up until the up limit, L1 drives it down until the down limit, slowing down near the bottom (and slowly past it, in case the encoder reset with the lift raised), neither (or both) holds it
void lift_update();
