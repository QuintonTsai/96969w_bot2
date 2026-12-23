#include "main.h"
#include "active.hpp"
#include "autons.hpp"
#include "claw.hpp"
#include "lift.hpp"
#include "robot.hpp"

/**
 * Runs as soon as the program starts. All other competition modes are blocked by initialize; keep it
 * under a few seconds.
 */
void initialize() {
	pros::lcd::initialize();
	chassis.calibrate();
	lift_init();
	active_init();
	// zero mechanism sensors here too, once at program start, so auton and driver control share a reference

	// set up here rather than in competition_initialize so it also works without a field/competition switch
	auton_selector_init();

	// show the odometry pose on lines 1-3 of the brain screen (line 0 is the auton selector),
	// used to measure/tune auton targets; add mechanism sensors on lines 4+
	pros::Task pose_display([]() {
		while (true) {
			lemlib::Pose pose = chassis.getPose();
			// LemLib tracks in inches; shown in cm to match driveToPose / driveTo
			pros::lcd::print(1, "X: %.1f cm", pose.x * 2.54);
			pros::lcd::print(2, "Y: %.1f cm", pose.y * 2.54);
			pros::lcd::print(3, "Theta: %.1f deg", pose.theta);
			// lift rotation sensor, in degrees from the bottom; up should be positive; then the claw distance sensor
			// (port 7), in mm: a pin in the claw reads CLAW_PIN_MIN_MM-CLAW_PIN_MAX_MM (src/claw.cpp), 9999 is nothing seen
			pros::lcd::print(4, "Lift: %.1f deg  Claw: %d mm", lift_position(), claw_distance.get());
			// raw drive sticks (left Y, right X); if they aren't 0 with the sticks let go, that's drift
			pros::lcd::print(5, "Sticks: %d / %d", master.get_analog(ANALOG_LEFT_Y), master.get_analog(ANALOG_RIGHT_X));
			// the color active_color() stops on (TARGET_COLOR in autons.cpp), then each color sensor (port 3, port 4): hue 0-360
			// (red near 0/360, blue near 220) / proximity 0-255 (higher is closer)
			pros::lcd::print(7, "%s  3: %.0f/%d  4: %.0f/%d", TARGET_COLOR == Color::RED ? "RED" : "BLUE",
			                 color_sensor_3.get_hue(), color_sensor_3.get_proximity(), color_sensor_4.get_hue(),
			                 color_sensor_4.get_proximity());
			pros::delay(50);
		}
	});
}

/**
 * Runs while the robot is disabled by the field or competition switch.
 */
void disabled() {}

/**
 * Runs after initialize() and before autonomous when connected to the field or competition switch.
 */
void competition_initialize() {}

void autonomous() {
	run_selected_auton();
}

void opcontrol() {
	// LemLib motions run in their own task, so one still running when auton is cut off would keep
	// driving the motors and fight the joysticks until it times out
	chassis.cancelAllMotions();
	// the same for the lift: if auton was cut off partway through lift_place_pin(), the lift buttons would stay dead
	lift_driver_start();
	left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
	right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);

	while (true) {
		// arcade: left stick forward/back, right stick turns
		// negated so pushing the stick forward drives the robot the other way (forward and back swapped)
		int dir = -master.get_analog(ANALOG_LEFT_Y);
		int turn = master.get_analog(ANALOG_RIGHT_X);
		// desaturateBias favors turning authority over throttle when motors would otherwise saturate,
		// so turning stays responsive even at high forward/backward speed
		chassis.arcade(dir, turn, false, 0.5);

		// mechanism controls go here; for anything bigger than a button-to-motor mapping, put it in its
		// own file (like src/lift.cpp + include/lift.hpp) and call an update function from this loop
		lift_update();
		claw_update();
		active_update();

		// R2 held spins the intake, DOWN held reverses it, neither stops it
		if (master.get_digital(DIGITAL_R2)) {
			intake_motor.move(127);
		} else if (master.get_digital(DIGITAL_DOWN)) {
			intake_motor.move(-127);
		}
		else {
			intake_motor.brake();
		}


		pros::delay(20);
	}
}
