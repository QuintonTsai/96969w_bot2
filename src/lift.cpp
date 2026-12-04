#include "lift.hpp"
#include "robot.hpp"

// lowest the lift may be driven, in motor degrees from where it was zeroed (all the way down)
// raise it a little if the lift still slams into the bottom from momentum
constexpr double LIFT_DOWN_LIMIT = 0;
// highest the lift may be driven, in motor degrees from the bottom (measured: 2.081 rotations)
constexpr double LIFT_UP_LIMIT = 748;
// at or below the down limit L1 still pushes, just slowly: the motors reset their encoders to 0 when they lose
// power for a moment (loose cable, brownout) or the program restarts, and if that happens with the lift raised the
// encoder thinks it's already at the bottom; this way the lift still comes down instead of getting stuck up
// it's also the speed the lift eases down to as it reaches the bottom (see LIFT_SLOW_ZONE)
// make it less negative (e.g. -20) for a softer landing, but not so small the lift stops short of the bottom
constexpr int LIFT_SLOW_DOWN_SPEED = -30;
// full speed L1 drives the lift down at when it's well above the bottom
constexpr int LIFT_DOWN_SPEED = -100;
// how far above the bottom the lift starts slowing down, in motor degrees; inside this zone the down speed
// ramps smoothly from LIFT_DOWN_SPEED to LIFT_SLOW_DOWN_SPEED, so it doesn't slam into the bottom
// make it bigger if it still lands hard, smaller if the slow part of the trip takes too long
constexpr double LIFT_SLOW_ZONE = 200;

// how high lift_bump() raises the lift off the bottom, in motor degrees; just enough that the claw pin clears the ground
constexpr double LIFT_BUMP_HEIGHT = 20;

// true while lift_bump() is moving the lift up to LIFT_BUMP_HEIGHT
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

void lift_update() {
	bool up = master.get_digital(DIGITAL_L2);
	bool down = master.get_digital(DIGITAL_L1);
	// group position reads the first motor (port 13); the reversed one is already flipped so up is positive
	double pos = lift_mg.get_position();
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
		int speed = LIFT_DOWN_SPEED;
		if (pos < LIFT_SLOW_ZONE) {
			// how far through the slow zone it still has to go: 1 at the top of the zone, 0 at the bottom
			double t = pos / LIFT_SLOW_ZONE;
			speed = LIFT_SLOW_DOWN_SPEED + (LIFT_DOWN_SPEED - LIFT_SLOW_DOWN_SPEED) * t;
		}
		lift_mg.move(speed);
	} else if (down && !up) {
		lift_mg.move(LIFT_SLOW_DOWN_SPEED);
	} else {
		// brake() applies the hold brake mode set in lift_init
		lift_mg.brake();
	}
}
