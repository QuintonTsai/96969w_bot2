#include "lift.hpp"
#include "claw.hpp"
#include "robot.hpp"
#include <atomic>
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
constexpr int LIFT_DOWN_SPEED = -127;

// LIFT_SOFT_LANDING: true slows the lift down as it gets near the bottom (the slow zone below);
// false skips that and L1 drives down at LIFT_DOWN_SPEED the whole way to LIFT_DOWN_LIMIT
// LIFT_SLOW_ZONE and LIFT_LAND_SPEED only do anything when this is true
constexpr bool LIFT_SOFT_LANDING = false;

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
constexpr int LIFT_SLOW_DOWN_SPEED = -100;

// LIFT_BUMP_HEIGHT: how high lift_bump() raises the lift when the claw closes, so the claw pin clears the ground
// raise it if the pin still scrapes, lower it if the lift goes up more than it needs to
constexpr double LIFT_BUMP_HEIGHT = 20;

// LIFT_UP_BUTTON_HEIGHT: where a tap of UP sends the lift, from wherever it is (up or down)
constexpr double LIFT_UP_BUTTON_HEIGHT = 18;

// LIFT_GOTO_TOLERANCE: how close to the target lift_go_to() has to get before it's done and the hold brake takes over
constexpr double LIFT_GOTO_TOLERANCE = 5;

// lift_home() settings, for finding the real bottom in auton when banding keeps the lift from getting all the way down
// LIFT_HOME_SPEED: motor power lift_home() pushes down with; strong enough to beat the bands all the way to the bottom
constexpr int LIFT_HOME_SPEED = -80;
// LIFT_HOME_STALL_RPM: below this speed the lift counts as not moving
constexpr double LIFT_HOME_STALL_RPM = 10;
// LIFT_HOME_STALL_MS: how long it has to stay not moving before that's taken as the bottom
constexpr uint32_t LIFT_HOME_STALL_MS = 150;
// LIFT_HOME_SPINUP_MS: ignore the first part of the push; the motor reads 0 rpm before it's had time to start moving
constexpr uint32_t LIFT_HOME_SPINUP_MS = 250;
// LIFT_HOME_TIMEOUT: give up after this long without finding the bottom, so a jammed lift can't stall the whole auton
constexpr uint32_t LIFT_HOME_TIMEOUT = 2000;

// lift_place_pin() settings: it lowers the lift with a pin in the claw, opens the claw when the lift gets stuck on the
// stack, then keeps going down to the bottom (using lift_home(), so the LIFT_HOME_ settings above cover that part)
// LIFT_PLACE_SPEED: motor power it lowers with until the pin lands; it has to beat the bands, or the lift stops in
// mid-air, looks stuck, and drops the pin early. If that happens make it more negative; if the pin slams onto the
// stack, less negative
constexpr int LIFT_PLACE_SPEED = -70;
// LIFT_PLACE_STALL_MS: how long the lift has to stay stuck before the claw opens; raise it if the claw opens on a
// snag before the pin is on the stack, lower it if it pauses too long on the stack before letting go
constexpr uint32_t LIFT_PLACE_STALL_MS = 10;
// LIFT_PLACE_TIMEOUT: give up after this long without the lift getting stuck; the claw stays closed and the lift holds
constexpr uint32_t LIFT_PLACE_TIMEOUT = 3000;

// going_to: true while lift_go_to() is moving the lift to goto_target; L1/L2 and the hold brake leave the lift
// alone until it gets there or a button cancels it
static bool going_to = false;
static double goto_target = 0;

// placing: true while lift_place_pin() is running; lift_update(), UP and the claw bump leave the lift alone meanwhile
// lift_cancel: set by lift_update() (B, L1 or L2) to stop a lift_place_pin() running in the background
// atomic because in driver control lift_place_pin() runs in its own task, alongside lift_update()
static std::atomic<bool> placing{false};
static std::atomic<bool> lift_cancel{false};

// start moving the lift to target (motor degrees from the bottom); lift_update() finishes it
static void lift_go_to(double target) {
	// lift_place_pin() is driving the lift; don't fight it
	if (placing) {
		return;
	}
	going_to = true;
	goto_target = target;
	lift_mg.move_absolute(target, 100);
}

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
		lift_go_to(LIFT_BUMP_HEIGHT);
	}
}

// drive the lift at power until it stops moving (under LIFT_HOME_STALL_RPM for stall_ms), ignoring the first
// LIFT_HOME_SPINUP_MS while the motor gets going; waits until then
// returns true if it stopped, false if it timed out or lift_cancel was set; leaves the motor running either way
static bool lower_until_stuck(int power, uint32_t stall_ms, uint32_t timeout) {
	uint32_t start = pros::millis();
	// still_since: when the lift stopped moving, 0 while it's still moving
	uint32_t still_since = 0;

	lift_mg.move(power);
	while (!lift_cancel && pros::millis() - start < timeout) {
		bool still = std::fabs(lift_mg.get_actual_velocity()) < LIFT_HOME_STALL_RPM;
		if (!still || pros::millis() - start < LIFT_HOME_SPINUP_MS) {
			still_since = 0;
		} else if (still_since == 0) {
			still_since = pros::millis();
		} else if (pros::millis() - still_since >= stall_ms) {
			return true;
		}
		pros::delay(10);
	}
	return false;
}

bool lift_home() {
	bool found_bottom = lower_until_stuck(LIFT_HOME_SPEED, LIFT_HOME_STALL_MS, LIFT_HOME_TIMEOUT);

	// hold where it stopped; the hold brake keeps the bands from pulling it back up
	lift_mg.brake();
	// only zero if it really stopped on the bottom; after a timeout the position is unknown, so keep the old zero
	if (found_bottom) {
		lift_zero();
	}
	return found_bottom;
}

bool lift_place_pin() {
	placing = true;
	lift_cancel = false;
	bool done = false;

	// lower until the pin lands on the stack and the lift gets stuck
	if (lower_until_stuck(LIFT_PLACE_SPEED, LIFT_PLACE_STALL_MS, LIFT_PLACE_TIMEOUT)) {
		// let go of the pin, and with the claw off it, keep going down to the bottom
		claw_set_closed(false);
		done = lift_home();
	}

	lift_mg.brake();
	lift_cancel = false;
	placing = false;
	return done;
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

	// tap B to run lift_place_pin() in its own task, so driving keeps working while it goes; tap B again to cancel it
	if (master.get_digital_new_press(DIGITAL_B)) {
		if (placing) {
			lift_cancel = true;
		} else {
			// set here, not just in lift_place_pin(), so the lines below leave the lift alone from this loop on
			placing = true;
			going_to = false;
			pros::Task place_task([] { lift_place_pin(); });
		}
	}
	if (placing) {
		// L1 or L2 cancels it too
		if (up || down) {
			lift_cancel = true;
		}
		// lift_place_pin() is driving the lift; once it's done (or cancelled), the code below takes back over
		return;
	}

	// tap UP to send the lift to LIFT_UP_BUTTON_HEIGHT
	if (master.get_digital_new_press(DIGITAL_UP)) {
		lift_go_to(LIFT_UP_BUTTON_HEIGHT);
	}
	// either button takes over from a go-to (UP or a claw bump) in progress
	if (up || down) {
		going_to = false;
	}
	// stop once it's there; brake() below then holds it
	if (going_to && std::fabs(pos - goto_target) <= LIFT_GOTO_TOLERANCE) {
		going_to = false;
	}

	if (going_to) {
		// move_absolute from lift_go_to() is still driving it, so leave it alone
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
