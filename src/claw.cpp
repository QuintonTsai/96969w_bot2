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

// CLAW_BUMP_BACKUP_CM: after R1 closes the claw, backing the robot up this far bumps the lift up
// lower it if the pin scrapes before the lift goes up, raise it if the lift goes up too soon
constexpr double CLAW_BUMP_BACKUP_CM = 3;

// bump_waiting: R1 closed the claw and the lift hasn't been bumped yet; bump_pose: where the robot is backing up from
static bool bump_waiting = false;
static lemlib::Pose bump_pose(0, 0, 0);

void claw_set_closed(bool closed) {
	// goes through claw_grip_extended so the R1 toggle in driver control picks up where auton left it
	claw_grip_extended = closed ? CLAW_CLOSED : !CLAW_CLOSED;
	claw_grip.set_value(claw_grip_extended);
}

bool claw_is_closed() {
	return claw_grip_extended == CLAW_CLOSED;
}

void claw_set_raised(bool raised) {
	claw_raise.set_value(raised ? CLAW_RAISED : !CLAW_RAISED);
}

// CLAW_PIN_MIN_MM / CLAW_PIN_MAX_MM: the distance sensor reading (mm, brain screen line 4) that means a pin is in the
// claw; measured 35-46. If the claw closes before the pin is all the way in, lower the max; if it misses pins, widen it
constexpr int CLAW_PIN_MIN_MM = 35;
constexpr int CLAW_PIN_MAX_MM = 46;

bool claw_grab_pin(uint32_t timeout) {
	uint32_t start = pros::millis();
	bool found = false;
	while (pros::millis() - start < timeout) {
		int mm = claw_distance.get();
		if (mm >= CLAW_PIN_MIN_MM && mm <= CLAW_PIN_MAX_MM) {
			found = true;
			break;
		}
		pros::delay(10);
	}
	claw_set_closed(true);
	return found;
}

void claw_update() {
	// get_digital_new_press is true only on the loop the button goes down, so holding it doesn't keep toggling
	if (master.get_digital_new_press(DIGITAL_R1)) {
		claw_grip_extended = !claw_grip_extended;
		claw_grip.set_value(claw_grip_extended);
		// opening it again calls off the bump
		bump_waiting = claw_is_closed();
		bump_pose = chassis.getPose();
	}

	// B opening the claw calls it off too
	if (!claw_is_closed()) {
		bump_waiting = false;
	}
	// lift the claw pin off the ground once the robot backs away with it
	if (bump_waiting) {
		double back_cm = backed_up_cm(bump_pose);
		if (back_cm >= CLAW_BUMP_BACKUP_CM) {
			bump_waiting = false;
			lift_bump();
		} else if (back_cm < 0) {
			// still rolling forward, so measure the backing up from here
			bump_pose = chassis.getPose();
		}
	}

	// X raises the claw, A lowers it; pressing the one it's already at does nothing
	if (master.get_digital_new_press(DIGITAL_X)) {
		claw_raise.set_value(CLAW_RAISED);
	} else if (master.get_digital_new_press(DIGITAL_A)) {
		claw_raise.set_value(!CLAW_RAISED);
	}
}
