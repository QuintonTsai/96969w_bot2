#include "lift.hpp"
#include "claw.hpp"
#include "robot.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>

// positions are in rotation sensor (port 5) degrees from where the lift was zeroed (all the way down), up is positive;
// the lift's whole travel is about 145 degrees. Nothing reads the motor encoders
// speeds passed to move() are motor power from -127 (full down) to 127 (full up)

// the bottom is wherever the limit switch (port C) gets pressed: the lift stops going down there, and the sensor is
// zeroed every time the switch is pressed

// LIFT_DOWN_COAST: true: L1 doesn't push the lift down, the motors just coast and gravity lowers it; false: the motors
// drive it down with the L1 speeds below. B always just coasts
constexpr bool LIFT_DOWN_COAST = true;

// LIFT_DOWN_LIMIT: L1 drives down at normal speed until the lift reaches this position, then slowly
// (LIFT_SLOW_DOWN_SPEED) the rest of the way to the switch
// raise it a little (e.g. 2) if the lift still slams into the bottom from momentum
constexpr double LIFT_DOWN_LIMIT = 0;

// LIFT_UP_LIMIT: the top; L2 stops driving up once the lift reaches this position (measured: 145 degrees)
// lower it a little if the lift coasts past and hits the top hard
constexpr double LIFT_UP_LIMIT = 190;

// LIFT_UP_SPEED: motor power L2 drives up with, 127 is full power
constexpr int LIFT_UP_SPEED = 127;

// LIFT_DOWN_SPEED: motor power L1 drives down with while the lift is above the slow zone (or all the way down,
// when LIFT_SOFT_LANDING is false)
// more negative is faster, -127 is full power
constexpr int LIFT_DOWN_SPEED = -80;

// LIFT_SOFT_LANDING: true slows the lift down as it gets near the bottom (the slow zone below);
// false skips that and L1 drives down at LIFT_DOWN_SPEED the whole way to LIFT_DOWN_LIMIT
// LIFT_SLOW_ZONE and LIFT_LAND_SPEED only do anything when this is true
constexpr bool LIFT_SOFT_LANDING = true;

// LIFT_SLOW_ZONE: how far above the bottom the lift starts slowing down for the landing
// make it bigger if it still lands hard, smaller if the slow part of the trip takes too long
constexpr double LIFT_SLOW_ZONE = 29;

// LIFT_LAND_SPEED: motor power the lift is down to when it reaches the bottom; between the top of the zone and the
// bottom the power eases smoothly from LIFT_DOWN_SPEED to this
// it's a fixed power, nothing adds more if the lift bogs down, so it has to be enough to keep the lift moving:
// if the lift stops short of the bottom, make it more negative; if it lands hard, make it less negative
constexpr int LIFT_LAND_SPEED = -50;

// LIFT_SLOW_DOWN_SPEED: motor power L1 drives down with once the sensor says the lift is at or below LIFT_DOWN_LIMIT
// but the switch isn't pressed yet; normally that's only the last bit, but if the zero was taken with the lift raised
// (the program started with it up), the lift still comes down to the switch, which fixes the zero
constexpr int LIFT_SLOW_DOWN_SPEED = -100;

// LIFT_SOFT_STOP_MS: how long the lift takes to ease to a stop when L1 is let go, instead of stopping dead and bouncing
// raise it if it still bounces, lower it if it drifts down too far after letting go; 0 stops it right away
constexpr uint32_t LIFT_SOFT_STOP_MS = 150;

// LIFT_BUMP_HEIGHT: how high lift_bump() raises the lift when the claw closes, so the claw pin clears the ground
// raise it if the pin still scrapes, lower it if the lift goes up more than it needs to
constexpr double LIFT_BUMP_HEIGHT = 25;

// LIFT_RIGHT_HEIGHT: the idle height; a tap of RIGHT, or backing away after B places a pin, lowers the lift to the limit
// switch, zeroes it there (like lift_home()), then raises it to this height and holds it
constexpr double LIFT_RIGHT_HEIGHT = 8.5; //8.5
// LIFT_UP_HEIGHT: UP does the same as RIGHT, but raises to this height instead
constexpr double LIFT_UP_HEIGHT = 9;
// LIFT_MACRO_SPEED: the most power RIGHT, UP and Y raise with (it still slows down near the height)
constexpr int LIFT_MACRO_SPEED = 60;
// LIFT_MACRO_DOWN_SPEED: motor power RIGHT, UP and Y lower to the switch with (lift_home() in auton uses
// LIFT_HOME_SPEED); less negative is slower, but it has to beat the bands or it times out without reaching the switch
constexpr int LIFT_MACRO_DOWN_SPEED = -50;
// LIFT_Y_HEIGHT: Y does the same as RIGHT (lower to the switch, zero, pause, raise at LIFT_MACRO_SPEED), but raises
// to this height instead; Y also toggles the active rollers, like LEFT (src/active.cpp)
constexpr double LIFT_Y_HEIGHT = 55;
// LIFT_Y_NEAR: if the lift is already within this many degrees of LIFT_Y_HEIGHT, Y leaves the lift alone and only
// toggles the rollers; raise it if Y still resets the lift when it's close enough, lower it if Y skips when it shouldn't
constexpr double LIFT_Y_NEAR = 8;

// LIFT_IDLE_BACKUP_CM: after B places a pin, backing the robot up this far drops the lift to the bottom, then raises it to idle
// raise it if the claw hits the stack on the way down, lower it if the lift waits too long to drop
constexpr double LIFT_IDLE_BACKUP_CM = 15;
// LIFT_IDLE_PRESS_MS: when backing away drops the lift, or B drops it onto the switch, it keeps pushing down until the limit switch has been pressed
// this long without a break, then raises to idle; RIGHT doesn't do this, it just pauses on the bottom and raises
constexpr uint32_t LIFT_IDLE_PRESS_MS = 500;

// lift_go_to() / lift_move_by() drive with a P controller: power = LIFT_GOTO_KP * degrees still to go, capped at
// LIFT_GOTO_SPEED, so it slows down as it gets close instead of overshooting
// LIFT_GOTO_SPEED: the most power it drives with, when it's far from the target
constexpr int LIFT_GOTO_SPEED = 100;
// LIFT_GOTO_KP: power per degree from the target; at 5 it runs at full LIFT_GOTO_SPEED until 20 degrees away
// raise it if it's slow to settle on the target, lower it if it still overshoots or bounces
constexpr double LIFT_GOTO_KP = 5;
// LIFT_GOTO_MIN_SPEED: the least power it drives with, so it doesn't stall just short of the target against the
// lift's weight or the bands; raise it if it stops short and never finishes, lower it if it overshoots small moves
constexpr int LIFT_GOTO_MIN_SPEED = 30;

// LIFT_GOTO_TOLERANCE: how close to the target a go-to has to get before it's done and the hold brake takes over
constexpr double LIFT_GOTO_TOLERANCE = 1;

// lift_home() settings: it drives the lift down until the limit switch is pressed
// LIFT_HOME_SPEED: motor power lift_home() pushes down with; strong enough to beat the bands all the way to the bottom
constexpr int LIFT_HOME_SPEED = -80;
// LIFT_HOME_TIMEOUT: give up after this long without the switch getting pressed, so a jammed lift (or an unplugged
// switch) can't stall the whole auton
constexpr uint32_t LIFT_HOME_TIMEOUT = 2000;

// place settings: lowers the lift with a pin in the claw and opens the claw when the lift gets stuck on the stack; then
// lift_place_pin() (auton) keeps going down to the bottom (using lift_home(), so the LIFT_HOME_ settings above cover
// that part), and B (driver control) raises the lift a little (LIFT_PLACE_RAISE) off the pin instead
// LIFT_PLACE_SPEED: motor power it lowers with until the pin lands; it has to beat the bands, or the lift stops in
// mid-air, looks stuck, and drops the pin early. If that happens make it more negative; if the pin slams onto the
// stack, less negative
constexpr int LIFT_PLACE_SPEED = -65;
// LIFT_PLACE_SLOW_SPEED: B only: the longer the lift has been going down, the slower it goes, easing from
// LIFT_PLACE_SPEED to this; tapping B again speeds it back up to LIFT_PLACE_SPEED and the easing starts over
// it has to beat the bands too, or the pin gets dropped early
constexpr int LIFT_PLACE_SLOW_SPEED = -50;
// LIFT_PLACE_SLOW_MS: B only: how long it takes to ease down to LIFT_PLACE_SLOW_SPEED
constexpr uint32_t LIFT_PLACE_SLOW_MS = 1000;
// LIFT_PLACE_STALL_MS: how long the lift has to stay stuck before the claw opens; raise it if the claw opens on a
// snag before the pin is on the stack, lower it if it pauses too long on the stack before letting go
constexpr uint32_t LIFT_PLACE_STALL_MS = 10;
// LIFT_COAST_MIN_MS: B only: how long after the tap before it starts checking whether the lift has stopped dropping, so
// the claw can't open before then
constexpr uint32_t LIFT_COAST_MIN_MS = 500;
// LIFT_COAST_STALL_MS: B only: how long the lift has to stop dropping (the stack is holding it) before the claw opens
constexpr uint32_t LIFT_COAST_STALL_MS = 50;
// LIFT_PLACE_STALL_DPS: below this speed (sensor degrees per second) the lift counts as stuck on the stack
constexpr double LIFT_PLACE_STALL_DPS = 12;
// LIFT_PLACE_SPINUP_MS: ignore the first part of the push; the lift reads 0 speed before it's had time to start moving
constexpr uint32_t LIFT_PLACE_SPINUP_MS = 250;
// LIFT_PLACE_TIMEOUT: give up after this long without the lift getting stuck; the claw stays closed and the lift holds
// tapping B again starts this over too
constexpr uint32_t LIFT_PLACE_TIMEOUT = 3000;
// LIFT_PLACE_OPEN_MS: B only: how long to wait for the claw to open before raising, so it doesn't lift the pin back off
constexpr uint32_t LIFT_PLACE_OPEN_MS = 100;
// LIFT_PLACE_RAISE: B only: how many sensor degrees the lift goes up after letting go of the pin
constexpr double LIFT_PLACE_RAISE = 10;

// going_to: true while the go-to task is moving the lift to goto_target; L1/L2 and the hold brake leave the lift
// alone until it gets there or a button cancels it
// atomic because the go-to task runs alongside lift_update() and auton
static std::atomic<bool> going_to{false};
static std::atomic<double> goto_target{0};
// goto_speed: the most power this go-to drives with (LIFT_GOTO_SPEED unless lift_move_by() was given one)
static std::atomic<int> goto_speed{LIFT_GOTO_SPEED};

// placing: true while lift_place_pin() or the RIGHT macro is running; lift_update(), RIGHT and the claw bump leave the lift
// alone meanwhile
// lift_cancel: set by lift_update() (L1 or L2, or B during the RIGHT macro) to stop a B or RIGHT macro running in the
// background
// b_placing: true while it's B's macro that's running, so another tap of B speeds it up instead of cancelling it
// place_ease_start: when the lift started going down to place, or when B was last tapped to speed it up
// atomic because in driver control those run in their own task, alongside lift_update()
static std::atomic<bool> placing{false};
static std::atomic<bool> lift_cancel{false};
static std::atomic<bool> b_placing{false};
static std::atomic<uint32_t> place_ease_start{0};
// place_push: set when B is tapped again, so the motors push the lift down even with LIFT_DOWN_COAST
static std::atomic<bool> place_push{false};

// stop the lift and hold it where it is
static void lift_hold() {
	lift_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	lift_mg.brake();
}

// let go of the lift, so gravity lowers it; lift_hold() stops it again
static void lift_coast() {
	lift_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	lift_mg.brake();
}

// whether the lift is all the way down, pressing the limit switch
static bool lift_at_bottom() {
	return lift_limit.get_value();
}

double lift_position() {
	// the sensor reads centidegrees
	return lift_rotation.get_position() / 100.0;
}

// start moving the lift to target (sensor degrees from the bottom), with at most max_speed power; the go-to task
// finishes it
static void lift_go_to(double target, int max_speed = LIFT_GOTO_SPEED) {
	// lift_place_pin() is driving the lift; don't fight it
	if (placing) {
		return;
	}
	goto_target = target;
	goto_speed = max_speed;
	going_to = true;
}

void lift_move_by(double degrees, uint32_t timeout, int max_speed) {
	lift_go_to(lift_position() + degrees, max_speed);
	// timeout 0: don't wait, the go-to task finishes it in the background
	uint32_t start = pros::millis();
	while (timeout > 0 && going_to && pros::millis() - start < timeout) {
		pros::delay(10);
	}
}

// runs the whole program: zeroes the lift whenever it's on the switch, and while going_to is set, drives the lift
// toward goto_target, then holds it there
static void goto_task() {
	while (true) {
		bool at_bottom = lift_at_bottom();
		if (at_bottom) {
			lift_zero();
		}
		if (going_to) {
			double error = goto_target - lift_position();
			// done once it's there, or if it's going down and already on the switch
			if (std::fabs(error) <= LIFT_GOTO_TOLERANCE || (error < 0 && at_bottom)) {
				going_to = false;
				lift_hold();
			} else {
				// the floor can't be above the cap, in case a move asked for less than LIFT_GOTO_MIN_SPEED
				double max_power = goto_speed;
				double power = std::clamp(LIFT_GOTO_KP * std::fabs(error),
				                          std::fmin((double)LIFT_GOTO_MIN_SPEED, max_power), max_power);
				lift_mg.move(error > 0 ? power : -power);
			}
		}
		pros::delay(10);
	}
}

void lift_init() {
	lift_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	lift_zero();
	pros::Task go_to(goto_task);
}

void lift_driver_start() {
	placing = false;
	lift_cancel = false;
	b_placing = false;
	place_push = false;
	going_to = false;
	lift_hold();
}

void lift_zero() {
	lift_rotation.reset_position();
}

void lift_bump() {
	// only raise it if it's below the bump height; if it's already higher the pin is clear
	if (lift_position() < LIFT_BUMP_HEIGHT) {
		lift_go_to(LIFT_BUMP_HEIGHT);
	}
}

// lower the lift at speed (motor power) until it stops moving (under stall_dps for stall_ms), ignoring the first
// LIFT_PLACE_SPINUP_MS while the motor gets going; waits until then
// ease: for B: coast down if LIFT_DOWN_COAST is on and B hasn't been tapped again; otherwise slow down toward
// LIFT_PLACE_SLOW_SPEED the longer it goes
// returns true if it stopped, false if it timed out or lift_cancel was set; leaves the motor running either way
static bool lower_until_stuck(int speed, bool ease, double stall_dps, uint32_t stall_ms, uint32_t timeout) {
	uint32_t start = pros::millis();
	// still_since: when the lift stopped moving, 0 while it's still moving
	uint32_t still_since = 0;

	going_to = false;
	place_ease_start = start;
	place_push = false;
	while (!lift_cancel) {
		// read before millis(), so a tap of B in between can't make this negative
		uint32_t ease_start = place_ease_start;
		uint32_t elapsed = pros::millis() - ease_start;
		if (elapsed >= timeout) {
			break;
		}
		if (LIFT_DOWN_COAST && ease && !place_push) {
			lift_coast();
		} else {
			// t: how far through the easing it is, 0 at speed and 1 at LIFT_PLACE_SLOW_SPEED
			double t = ease ? std::fmin((double)elapsed / LIFT_PLACE_SLOW_MS, 1.0) : 0;
			lift_mg.move(speed + (LIFT_PLACE_SLOW_SPEED - speed) * t);
		}
		// the sensor reads centidegrees per second
		bool still = std::fabs(lift_rotation.get_velocity() / 100.0) < stall_dps;
		if (!still || pros::millis() - start < LIFT_PLACE_SPINUP_MS) {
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

// lift_home(), lowering with power instead of LIFT_HOME_SPEED
// press_ms: keep pushing until the switch has been pressed this long without a break (on top of the timeout)
static bool home(int power, uint32_t press_ms = 0) {
	uint32_t start = pros::millis();
	// pressed_since: when the switch got pressed, 0 while it isn't
	uint32_t pressed_since = 0;
	going_to = false;
	lift_mg.move(power);
	while (!lift_cancel && pros::millis() - start < LIFT_HOME_TIMEOUT + press_ms) {
		if (!lift_at_bottom()) {
			pressed_since = 0;
		} else if (pressed_since == 0) {
			pressed_since = pros::millis();
		}
		if (pressed_since != 0 && pros::millis() - pressed_since >= press_ms) {
			break;
		}
		pros::delay(10);
	}
	bool found_bottom = lift_at_bottom();

	// hold where it stopped; the hold brake keeps the bands from pulling it back up
	lift_hold();
	// only zero if it really reached the switch; after a timeout the position is unknown, so keep the old zero
	if (found_bottom) {
		lift_zero();
	}
	return found_bottom;
}

bool lift_home() {
	return home(LIFT_HOME_SPEED);
}

// lower the pin onto the stack and let go of it; then raise_after true raises the lift a little off the pin (B in
// driver control), false keeps going down to the bottom and zeroes it there (lift_place_pin(), for auton)
// speed: motor power it lowers with until the pin lands; home_speed: motor power for the rest of the way down
static bool place_pin(bool raise_after, int speed = LIFT_PLACE_SPEED, int home_speed = LIFT_HOME_SPEED) {
	placing = true;
	lift_cancel = false;
	bool done = false;

	// lower until the pin lands on the stack and the lift gets stuck
	if (lower_until_stuck(speed, raise_after, LIFT_PLACE_STALL_DPS, LIFT_PLACE_STALL_MS, LIFT_PLACE_TIMEOUT)) {
		// B: stop pushing down first, or the lift drops and bounces once the claw lets go
		if (raise_after) {
			lift_hold();
		}
		// let go of the pin
		claw_set_closed(false);
		if (raise_after) {
			// give the claw time to open before raising, or it lifts the pin back off
			pros::delay(LIFT_PLACE_OPEN_MS);
			done = true;
		} else {
			// with the claw off it, keep going down to the bottom
			done = home(home_speed);
		}
	}

	lift_hold();
	bool cancelled = lift_cancel;
	lift_cancel = false;
	b_placing = false;
	placing = false;
	// after placing, so lift_go_to() doesn't skip it; the go-to task raises it in the background
	if (raise_after && done && !cancelled) {
		lift_go_to(lift_position() + LIFT_PLACE_RAISE);
	}
	return done;
}

bool lift_place_pin() {
	return place_pin(false);
}

bool lift_place_pin(int speed) {
	return place_pin(false, speed, speed);
}

void lift_update() {
	// up / down: whether L2 / L1 is held right now
	bool up = master.get_digital(DIGITAL_L2);
	bool down = master.get_digital(DIGITAL_L1);
	// pos: where the lift is, in sensor degrees from the bottom
	double pos = lift_position();
	// at_bottom / at_top: whether the lift is on the switch / has reached the up limit, so L1 / L2 stop driving it
	bool at_bottom = lift_at_bottom();
	bool at_top = pos >= LIFT_UP_LIMIT;

	// tap B to let the lift coast down; once the stack has held it still for LIFT_COAST_STALL_MS, it holds there and opens
	// the claw. Tap B again, L1 or L2 to stop it. During the RIGHT macro B cancels that instead
	// coast_start: when B was tapped; coast_still_since: when the lift stopped dropping, 0 while it's still moving
	static bool b_coasting = false;
	static uint32_t coast_start = 0;
	static uint32_t coast_still_since = 0;
	// placed: B has placed a pin and the lift hasn't been dropped since; placed_pose: where the robot was when it did
	static bool placed = false;
	static lemlib::Pose placed_pose(0, 0, 0);
	if (master.get_digital_new_press(DIGITAL_B)) {
		if (placing) {
			lift_cancel = true;
		} else {
			b_coasting = !b_coasting;
			placed = false;
			coast_start = pros::millis();
			coast_still_since = 0;
			going_to = false;
		}
		/*
		// old B: feel the pin land on the stack, open the claw, then raise the lift a little
		if (b_placing) {
			place_ease_start = pros::millis();
			place_push = true;
		} else if (placing) {
			lift_cancel = true;
		} else {
			// set here, not just in place_pin(), so the lines below leave the lift alone from this loop on
			placing = true;
			b_placing = true;
			going_to = false;
			pros::Task place_task([] { place_pin(true); });
		}
		*/
	}
	if (placing) {
		// L1 or L2 cancels it
		if (up || down) {
			lift_cancel = true;
		}
		// lift_place_pin() is driving the lift; once it's done (or cancelled), the code below takes back over
		return;
	}

	// closing the claw again means it's on to the next pin, so don't drop the lift with it
	if (claw_is_closed()) {
		placed = false;
	}
	// backed_away: whether the robot has backed up far enough from the pin it placed to drop the lift; waits for L1 / L2
	// to be let go
	bool backed_away = placed && !up && !down && backed_up_cm(placed_pose) >= LIFT_IDLE_BACKUP_CM;

	// missed_stack: whether B's coast reached the switch (or started on it) instead of landing on a stack, so there's no
	// pin to let go of: skip opening the claw and backing away, and go straight to idle
	bool missed_stack = b_coasting && at_bottom && !up && !down;
	// press: push down on the switch for LIFT_IDLE_PRESS_MS before raising
	bool press = backed_away || missed_stack;

	// tap RIGHT, or back away after placing, to lower the lift to the bottom, zero it there, then raise it to
	// LIFT_RIGHT_HEIGHT and hold it; UP does the same but raises to LIFT_UP_HEIGHT, and Y to LIFT_Y_HEIGHT. It runs in
	// its own task, and B, L1 or L2 cancels it
	bool right_pressed = master.get_digital_new_press(DIGITAL_RIGHT);
	bool up_pressed = master.get_digital_new_press(DIGITAL_UP);
	bool y_pressed = master.get_digital_new_press(DIGITAL_Y);
	// the lift is already about at Y's height: leave it there (active.cpp still toggles the rollers on Y)
	if (y_pressed && std::fabs(pos - LIFT_Y_HEIGHT) <= LIFT_Y_NEAR) {
		y_pressed = false;
	}
	if (right_pressed || up_pressed || y_pressed || press) {
		// if more than one is tapped together, Y wins, then UP
		double height = y_pressed ? LIFT_Y_HEIGHT : up_pressed ? LIFT_UP_HEIGHT : LIFT_RIGHT_HEIGHT;
		// set here so the lines below leave the lift alone from this loop on
		placing = true;
		b_coasting = false;
		placed = false;
		going_to = false;
		pros::Task up_task([press, height] {
			lift_cancel = false;
			bool found_bottom = home(LIFT_MACRO_DOWN_SPEED, press ? LIFT_IDLE_PRESS_MS : 0);
			// RIGHT / UP / Y: a short pause on the bottom before raising; still counts as running, so B, L1 or L2 can cancel the raise
			if (found_bottom && !press) {
				pros::delay(300);
			}
			// raise only if nothing cancelled it during the pause
			bool raise = found_bottom && !lift_cancel;
			lift_cancel = false;
			placing = false;
			// if it timed out or was cancelled the zero wasn't reset, so don't trust it to raise to the right height
			if (raise) {
				lift_go_to(height, LIFT_MACRO_SPEED);
			}
		});
		return;
	}
	// either button takes over from a go-to (RIGHT or a claw bump) in progress
	if (up || down) {
		going_to = false;
	}
	// B's coast is over once the lift is down, or something else is moving it
	if (up || down || at_bottom || going_to) {
		b_coasting = false;
	}

	// was_lowering: whether L1 or B was lowering the lift last loop, to catch the moment it stops
	// stop_start / stop_rpm: when that was, and how fast the motors were turning then (negative is down)
	static bool was_lowering = false;
	static uint32_t stop_start = 0;
	static double stop_rpm = 0;
	bool lowering = false;

	if (going_to) {
		// the go-to task is driving it, so leave it alone
		stop_rpm = 0;
	} else if (up && !down && !at_top) {
		lift_mg.move(LIFT_UP_SPEED);
		stop_rpm = 0;
	} else if (b_coasting) {
		// the sensor reads centidegrees per second; ignore the start, before the lift has had time to get moving
		bool still = std::fabs(lift_rotation.get_velocity() / 100.0) < LIFT_PLACE_STALL_DPS;
		if (!still || pros::millis() - coast_start < LIFT_COAST_MIN_MS) {
			coast_still_since = 0;
		} else if (coast_still_since == 0) {
			coast_still_since = pros::millis();
		}
		if (coast_still_since != 0 && pros::millis() - coast_still_since >= LIFT_COAST_STALL_MS) {
			// hold first, or the lift drops and bounces once the claw lets go
			lift_hold();
			claw_set_closed(false);
			b_coasting = false;
			placed = true;
			placed_pose = chassis.getPose();
		} else {
			lowering = true;
			lift_coast();
		}
	} else if (down && !up && !at_bottom) {
		lowering = true;
		if (LIFT_DOWN_COAST) {
			lift_coast();
		} else if (pos <= LIFT_DOWN_LIMIT) {
			// the sensor says it's down but the switch doesn't, so the zero is off: come down slowly to the switch
			lift_mg.move(LIFT_SLOW_DOWN_SPEED);
		} else if (LIFT_SOFT_LANDING && pos < LIFT_SLOW_ZONE) {
			// t: how much of the slow zone is still left to go, 1 at the top of the zone and 0 at the bottom; the
			// power is LIFT_DOWN_SPEED at t = 1, LIFT_LAND_SPEED at t = 0, and in between proportionally
			double t = pos / LIFT_SLOW_ZONE;
			lift_mg.move(LIFT_LAND_SPEED + (LIFT_DOWN_SPEED - LIFT_LAND_SPEED) * t);
		} else {
			lift_mg.move(LIFT_DOWN_SPEED);
		}
	} else {
		if (was_lowering) {
			stop_start = pros::millis();
			// only ever eases downward; the clamp also covers the error value an unplugged motor reads
			stop_rpm = std::clamp(lift_mg.get_actual_velocity(), -100.0, 0.0);
		}
		uint32_t elapsed = pros::millis() - stop_start;
		if (stop_rpm < 0 && !at_bottom && elapsed < LIFT_SOFT_STOP_MS) {
			lift_mg.move_velocity(stop_rpm * (1 - (double)elapsed / LIFT_SOFT_STOP_MS));
		} else {
			stop_rpm = 0;
			lift_hold();
		}
	}
	was_lowering = lowering;
}
