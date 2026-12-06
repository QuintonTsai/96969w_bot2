#include "lift.hpp"
#include "robot.hpp"
#include <cmath>

// positions are in motor degrees from where the lift was zeroed (all the way down), up is positive
// speeds passed to move() are motor power from -127 (full down) to 127 (full up)
// lift_bump() uses move_absolute(), whose speed is in rpm; the lift is on a red cartridge, so 100 rpm is full speed

// LIFT_DOWN_LIMIT: the bottom; L1 drives down at normal speed until the lift reaches this position
// raise it a little (e.g. 10) if the lift still slams into the bottom from momentum
constexpr double LIFT_DOWN_LIMIT = 0;

// LIFT_UP_LIMIT: the top; L2 stops driving up once the lift reaches this position (measured: 2.081 rotations)
// lower it a little if the lift coasts past and hits the top hard
constexpr double LIFT_UP_LIMIT = 748;

// LIFT_DOWN_SPEED: motor power L1 drives down with while the lift is above the slow zone (or all the way down,
// when LIFT_SOFT_LANDING is false)
// more negative is faster, -127 is full power
constexpr int LIFT_DOWN_SPEED = -100;

// LIFT_SOFT_LANDING: true slows the lift down as it gets near the bottom (the slow zone below);
// false skips that and L1 drives down at LIFT_DOWN_SPEED the whole way to LIFT_DOWN_LIMIT
// LIFT_SLOW_ZONE and LIFT_LAND_SPEED only do anything when this is true
constexpr bool LIFT_SOFT_LANDING = true;

// LIFT_SLOW_ZONE: how far above the bottom the lift starts slowing down for the landing
// make it bigger if it still lands hard, smaller if the slow part of the trip takes too long
constexpr double LIFT_SLOW_ZONE = 150;

// LIFT_LAND_SPEED: motor power the lift is down to when it reaches the bottom; between the top of the zone and the
// bottom the power eases smoothly from LIFT_DOWN_SPEED to this
// it's a fixed power, nothing adds more if the lift bogs down, so it has to be enough to keep the lift moving:
// if the lift stops short of the bottom, make it more negative; if it lands hard, make it less negative
constexpr int LIFT_LAND_SPEED = -50;

// LIFT_SLOW_DOWN_SPEED: motor power L1 pushes down with once the encoder says the lift is at or below the bottom
// normally the lift is resting on the bottom here, so this just presses it down gently; it matters when the
// encoder resets to 0 with the lift raised (a motor losing power for a moment, or the program restarting) and
// thinks it's at the bottom: the lift still comes down, slowly, instead of getting stuck up
constexpr int LIFT_SLOW_DOWN_SPEED = -30;

// LIFT_BUMP_HEIGHT: how high lift_bump() raises the lift when the claw closes, so the claw pin clears the ground
// raise it if the pin still scrapes, lower it if the lift goes up more than it needs to
constexpr double LIFT_BUMP_HEIGHT = 20;

// lift_home() settings, for finding the real bottom in auton when banding keeps the lift from getting all the way down
// LIFT_HOME_SPEED: motor power lift_home() pushes down with; strong enough to beat the bands all the way to the bottom
constexpr int LIFT_HOME_SPEED = -80;
// LIFT_HOME_STALL_RPM: below this speed the lift counts as not moving
constexpr double LIFT_HOME_STALL_RPM = 2;
// LIFT_HOME_STALL_MS: how long it has to stay not moving before that's taken as the bottom
constexpr uint32_t LIFT_HOME_STALL_MS = 150;
// LIFT_HOME_SPINUP_MS: ignore the first part of the push; the motor reads 0 rpm before it's had time to start moving
constexpr uint32_t LIFT_HOME_SPINUP_MS = 250;
// LIFT_HOME_TIMEOUT: give up after this long without finding the bottom, so a jammed lift can't stall the whole auton
constexpr uint32_t LIFT_HOME_TIMEOUT = 2000;

// bumping: true while lift_bump() is raising the lift to LIFT_BUMP_HEIGHT; L1/L2 and the hold brake leave the lift
// alone until it gets there or a button cancels it
static bool bumping = false;

void lift_init() {
	lift_mg.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	lift_mg.set_encoder_units_all(pros::E_MOTOR_ENCODER_DEGREES);
	lift_zero();
}

void lift_zero() {
	lift_mg.tare_position_all();
}

void lift_bump() {
	// only raise it if it's below the bump height; if it's already higher the pin is clear
	if (lift_mg.get_position() < LIFT_BUMP_HEIGHT) {
		bumping = true;
		lift_mg.move_absolute(LIFT_BUMP_HEIGHT, 100);
	}
}

bool lift_home() {
	uint32_t start = pros::millis();
	// still_since: when the lift stopped moving, 0 while it's still moving
	uint32_t still_since = 0;
	bool found_bottom = false;

	lift_mg.move(LIFT_HOME_SPEED);
	while (pros::millis() - start < LIFT_HOME_TIMEOUT) {
		bool still = std::fabs(lift_mg.get_actual_velocity()) < LIFT_HOME_STALL_RPM;
		if (!still || pros::millis() - start < LIFT_HOME_SPINUP_MS) {
			still_since = 0;
		} else if (still_since == 0) {
			still_since = pros::millis();
		} else if (pros::millis() - still_since >= LIFT_HOME_STALL_MS) {
			found_bottom = true;
			break;
		}
		pros::delay(10);
	}

	// hold where it stopped; the hold brake keeps the bands from pulling it back up
	lift_mg.brake();
	// only zero if it really stopped on the bottom; after a timeout the position is unknown, so keep the old zero
	if (found_bottom) {
		lift_zero();
	}
	return found_bottom;
}

void lift_update() {
	// up / down: whether L2 / L1 is held right now
	bool up = master.get_digital(DIGITAL_L2);
	bool down = master.get_digital(DIGITAL_L1);
	// pos: where the lift is, in motor degrees from the bottom; the group reads its first motor (port 11), and the
	// reversed one is already flipped so up is positive on both
	double pos = lift_mg.get_position();
	// at_bottom / at_top: whether the lift has reached the down / up limit, so L1 / L2 stop driving it further
	bool at_bottom = pos <= LIFT_DOWN_LIMIT;
	bool at_top = pos >= LIFT_UP_LIMIT;

	// either button takes over from a bump in progress
	if (up || down) {
		bumping = false;
	}
	// stop bumping once it's there; brake() below then holds it
	if (bumping && pos >= LIFT_BUMP_HEIGHT - 5) {
		bumping = false;
	}

	if (bumping) {
		// move_absolute from lift_bump() is still driving it up, so leave it alone
	} else if (up && !down && !at_top) {
		lift_mg.move(127);
	} else if (down && !up && !at_bottom) {
		if (LIFT_SOFT_LANDING && pos < LIFT_SLOW_ZONE) {
			// t: how much of the slow zone is still left to go, 1 at the top of the zone and 0 at the bottom; the
			// power is LIFT_DOWN_SPEED at t = 1, LIFT_LAND_SPEED at t = 0, and in between proportionally
			double t = pos / LIFT_SLOW_ZONE;
			lift_mg.move(LIFT_LAND_SPEED + (LIFT_DOWN_SPEED - LIFT_LAND_SPEED) * t);
		} else {
			lift_mg.move(LIFT_DOWN_SPEED);
		}
	} else if (down && !up) {
		lift_mg.move(LIFT_SLOW_DOWN_SPEED);
	} else {
		// brake() applies the hold brake mode set in lift_init
		lift_mg.brake();
	}
}
