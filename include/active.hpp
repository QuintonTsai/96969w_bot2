#pragma once

#include <cstdint>

// active rollers: auton functions and driver control, in src/active.cpp

// call once in initialize(): turns on the color sensor's light and sets the rollers to brake when stopped
void active_init();

// for auton: start the rollers at rpm (green cartridges top out at 200; negative runs them backward); doesn't wait,
// they keep spinning until active_stop() or another active_ call
void active_run(int rpm);

// for auton: stop the rollers (they brake)
void active_stop();

// for auton: spin the rollers until the color sensor sees TARGET_COLOR (set in autons.cpp), then stop them; waits until
// then, at most timeout ms. Spins at ACTIVE_SEEK_RPM, like Y. Returns true if it saw the color, false if it timed out
bool active_color(uint32_t timeout);

// call every opcontrol loop: tap LEFT to start / stop the rollers; tap Y to spin them until the color sensor sees the
// color set by TARGET_COLOR in autons.cpp, then stop. Y or LEFT again stops it early, and it gives up after ACTIVE_SEEK_TIMEOUT_MS
void active_update();
