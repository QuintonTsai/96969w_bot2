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

	
	// example, replace with the real route:
	// driveRelative(target_heading, 50, 1500);
	// chassis.waitUntilDone();
	// target_heading -= 90;
	// chassis.turnToHeading(target_heading, 1000);
	// chassis.waitUntilDone();
	(void)target_heading;
}

void left_autonomous() {
	auton_start();
	float target_heading = 0;
	// raise the lift 40 degrees from where it is; move_relative doesn't wait, so give it a moment to get there
	driveRelative(target_heading, 10, 1200);
	chassis.waitUntilDone(); 
	lift_mg.move_relative(40, 100);
	pros::delay(200);
	driveRelative(target_heading, 6, 1200);
	chassis.waitUntilDone();
	lift_place_pin();
	driveRelative(target_heading, -5, 700);
	chassis.waitUntilDone();
	// turn right 90 degrees
	target_heading += 80;
	chassis.turnToHeading(target_heading, 1000);
	chassis.waitUntilDone();
	driveRelative(target_heading, 7.5, 700);
	chassis.waitUntilDone();
	// swing right 30 degrees: the right side stays locked and the left side drives around it
	target_heading += 62;
	chassis.swingToHeading(target_heading, lemlib::DriveSide::RIGHT, 700);
	chassis.waitUntilDone();
	claw_set_closed(true);
	pros::delay(100);
	lift_mg.move_relative(40, 100);
	target_heading -= 45;
	chassis.swingToHeading(target_heading, lemlib::DriveSide::RIGHT, 700);
	chassis.waitUntilDone();
	driveRelative(target_heading, -37, 1000);
	target_heading -= 45;
	chassis.turnToHeading(target_heading, 700);
	chassis.waitUntilDone();
	lift_mg.move_relative(40, 100);
	pros::delay(200);
	driveRelative(target_heading, 10, 700);
	chassis.waitUntilDone();
	lift_place_pin();
	driveRelative(target_heading, -37, 700);
	target_heading += 150;
	chassis.turnToHeading(target_heading, 700);
	chassis.waitUntilDone();
	driveRelative(target_heading, 48, 700);
	target_heading -= 30;
	chassis.swingToHeading(target_heading, lemlib::DriveSide::LEFT, 700);
	chassis.waitUntilDone();
	driveRelative(target_heading, 10, 700);
	claw_set_closed(true);
	
	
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
	{"Left", left_autonomous},
	{"Right", right_autonomous},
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
