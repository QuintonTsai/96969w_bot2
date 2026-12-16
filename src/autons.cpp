#include "autons.hpp"
#include "auton_helpers.hpp"
#include "claw.hpp"
#include "lift.hpp"
#include "robot.hpp"
#include <atomic>

// ---------------------------------------------------------------------------------------------------
// routines
// each one starts with auton_start(), then chains motions off target_heading (the heading it was
// aiming for) rather than the heading the last motion actually exited at
// ---------------------------------------------------------------------------------------------------

void right_autonomous() {
	auton_start();
	float target_heading = 0;
	claw_set_raised(true);
	// waits up to 1500 ms to get up there, since lift_home would cancel it
	lift_move_by(60, 1500);
	lift_home();
	lift_move_by(10, 400);
	target_heading = driveTo(-26, 17, 1500);
	chassis.waitUntilDone();
	lift_place_pin();
	pros::delay(100);
	target_heading -= 60;
	// right side locked: the left side drives backward and the robot pivots on its right wheels
	chassis.swingToHeading(target_heading, lemlib::DriveSide::RIGHT, 1000);
	lift_move_by(3, 400);
	// driveTo works out its heading from where the robot is when it's called, so let the swing finish first
	chassis.waitUntilDone();
	target_heading = driveTo(-47, -17, 1500);
	chassis.waitUntilDone();
	claw_set_closed(true);
	pros::delay(100);
	lift_move_by(40, 400);
	target_heading = turnTo(-60, -17, 1000);
	chassis.waitUntilDone();
	target_heading = driveTo(-47, 15, 1500);
	chassis.waitUntilDone();
	lift_place_pin();

	(void)target_heading;
}

void left_autonomous() {
	auton_start();
	float target_heading = 0;
	//guh?
	claw_set_raised(true);
	// waits up to 1500 ms to get up there, since lift_home would cancel it
	lift_move_by(60, 1500);
	lift_home();
	lift_move_by(20, 400);
	target_heading = driveTo(35, 20, 1500);
	chassis.waitUntilDone();
	lift_place_pin();
	pros::delay(100);
	target_heading += 60;
	// left side locked: the right side drives backward and the robot pivots on its left wheels
	chassis.swingToHeading(target_heading, lemlib::DriveSide::LEFT, 1000);
	lift_move_by(3, 400);
	// driveTo works out its heading from where the robot is when it's called, so let the swing finish first
	chassis.waitUntilDone();
	target_heading = driveTo(47, -17, 1500);
	chassis.waitUntilDone();
	claw_set_closed(true);
	pros::delay(100);
	lift_move_by(40, 400);
	target_heading = turnTo(60, -17, 1000);
	chassis.waitUntilDone();
	target_heading = driveTo(47, 15, 1500);
	chassis.waitUntilDone();
	lift_place_pin();
	
	/*
	target_heading += 52.5;
	chassis.turnToHeading(target_heading, 600);
	chassis.waitUntilDone();
	lift_move_by(20);
	driveRelative(15.9, 19.2, target_heading, 400);
	chassis.waitUntilDone();
	lift_place_pin();
	driveRelative(11.9, 16.1, target_heading, 400);
	// turn right 90 degrees
	target_heading += 70;
	chassis.turnToHeading(target_heading, 600);
	chassis.waitUntilDone();
	// end 13 cm forward and 7 cm right, facing 50 degrees further right; waits until it's done
	target_heading += 45;
	curveTo(target_heading, 20, 5, 1500);
	claw_set_closed(true);
	pros::delay(100);
	lift_move_by(40);
	target_heading -= 120;
	curveTo(target_heading, -5, 20, 1000);
	lift_move_by(35);
	driveRelative(21.7, 16.6, target_heading, 500);
	chassis.waitUntilDone();
	lift_place_pin();
	pros::delay(100);
	*/
	/*
	driveRelative(-4.1, -7.1, target_heading, 650);
	target_heading -= 45;
	chassis.turnToHeading(target_heading, 450);
	lift_move_by(4);
	chassis.waitUntilDone();
	driveRelative(-3.6, 4.9, target_heading, 400);
	chassis.waitUntilDone();
	claw_set_closed(false);
	pros::delay(100);
	driveRelative(-5.2, -32.0, target_heading, 650);
	lift_home();
	target_heading += 140;
	chassis.turnToHeading(target_heading, 850);
	chassis.waitUntilDone();
	driveRelative(24.0, -70.1, target_heading, 750);
	target_heading -= 30;
	chassis.swingToHeading(target_heading, lemlib::DriveSide::LEFT, 450);
	chassis.waitUntilDone();
	driveRelative(39.4, -78.6, target_heading, 450);
	chassis.waitUntilDone();
	claw_set_closed(true);
	*/
	
	
	(void)target_heading;
}

void no_autonomous() {}

// ---------------------------------------------------------------------------------------------------
// selector
// ---------------------------------------------------------------------------------------------------

struct Auton {
	const char* name;
	void (*run)();
};

// the first entry is selected by default
const Auton autons[] = {
	{"Right", right_autonomous},
	{"Left", left_autonomous},
	{"None", no_autonomous},
};
constexpr int auton_count = sizeof(autons) / sizeof(autons[0]);

std::atomic<int> selected_auton{0};

void render_auton_selector() {
	pros::lcd::print(0, "< Auton: %s >", autons[selected_auton.load()].name);
}

void select_previous_auton() {
	selected_auton.store((selected_auton.load() + auton_count - 1) % auton_count);
	render_auton_selector();
}

void select_next_auton() {
	selected_auton.store((selected_auton.load() + 1) % auton_count);
	render_auton_selector();
}

void auton_selector_init() {
	pros::lcd::register_btn0_cb(select_previous_auton);
	pros::lcd::register_btn2_cb(select_next_auton);
	render_auton_selector();
}

void run_selected_auton() {
	autons[selected_auton.load()].run();
}
