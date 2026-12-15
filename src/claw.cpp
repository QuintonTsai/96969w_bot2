#include "claw.hpp"
#include "robot.hpp"
#include "lift.hpp"

// both pistons start retracted (false) when the program starts
// if a button does the opposite of what you expect, that's fine: each tap just flips the piston
static bool claw_grip_extended = false;

// which piston state lifts the claw; if X lowers it and A raises it, change this to false
constexpr bool CLAW_RAISED = true;

// which grip piston state closes the claw; if the lift bumps up when the claw opens instead, flip this
constexpr bool CLAW_CLOSED = false;

// how long R1 waits after closing the claw before bumping the lift up, so the claw grips first
constexpr uint32_t CLAW_BUMP_DELAY_MS = 200;

void claw_set_closed(bool closed) {
	// goes through claw_grip_extended so the R1 toggle in driver control picks up where auton left it
	claw_grip_extended = closed ? CLAW_CLOSED : !CLAW_CLOSED;
	claw_grip.set_value(claw_grip_extended);
}

void claw_set_raised(bool raised) {
	claw_raise.set_value(raised ? CLAW_RAISED : !CLAW_RAISED);
}

void claw_update() {
	// get_digital_new_press is true only on the loop the button goes down, so holding it doesn't keep toggling
	if (master.get_digital_new_press(DIGITAL_R1)) {
		claw_grip_extended = !claw_grip_extended;
		claw_grip.set_value(claw_grip_extended);
		// lift the claw pin off the ground once it's had CLAW_BUMP_DELAY_MS to grab; in its own task so driving keeps
		// working meanwhile
		if (claw_grip_extended == CLAW_CLOSED) {
			pros::Task bump_task([] {
				pros::delay(CLAW_BUMP_DELAY_MS);
				// skip it if the claw was opened again during the wait
				if (claw_grip_extended == CLAW_CLOSED) {
					lift_bump();
				}
			});
		}
	}

	// X raises the claw, A lowers it; pressing the one it's already at does nothing
	if (master.get_digital_new_press(DIGITAL_X)) {
		claw_raise.set_value(CLAW_RAISED);
	} else if (master.get_digital_new_press(DIGITAL_A)) {
		claw_raise.set_value(!CLAW_RAISED);
	}
}
