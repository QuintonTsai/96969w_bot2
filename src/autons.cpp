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
	//guh?
	claw_set_raised(true);
	// waits up to 1500 ms to get up there, since lift_home would cancel it
	lift_move_by(120, 1500);
	lift_home();
	pros::delay(100);
	lift_move_by(30, 0, 5);
	driveRelative(target_heading, 7, 500, 127, 127);
	target_heading += 52.5;
	chassis.turnToHeading(target_heading, 600);
	chassis.waitUntilDone();
	lift_move_by(20);
	driveRelative(target_heading, 20, 400);
	chassis.waitUntilDone();
	lift_place_pin();
	driveRelative(target_heading, -5, 400);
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
	driveRelative(target_heading, 22, 500);
	chassis.waitUntilDone();
	lift_place_pin();
	pros::delay(100);
	
	/*
	driveRelative(target_heading, -35, 650);
	target_heading -= 45;
	chassis.turnToHeading(target_heading, 450);
	lift_move_by(4);
	chassis.waitUntilDone();
	driveRelative(target_heading, 12, 400);
	chassis.waitUntilDone();
	claw_set_closed(false);
	pros::delay(100);
	driveRelative(target_heading, -37, 650);
	lift_home();
	target_heading += 140;
	chassis.turnToHeading(target_heading, 850);
	chassis.waitUntilDone();
	driveRelative(target_heading, 48, 750);
	target_heading -= 30;
	chassis.swingToHeading(target_heading, lemlib::DriveSide::LEFT, 450);
	chassis.waitUntilDone();
	driveRelative(target_heading, 10, 450);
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
