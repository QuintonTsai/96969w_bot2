#include "autons.hpp"
#include "active.hpp"
#include "auton_helpers.hpp"
#include "claw.hpp"
#include "lift.hpp"
#include "robot.hpp"
#include <atomic>
#include <cstring>

// the auton that runs: "Left", "Right", "Skills" or "None" (a name from the `autons` list below); shown on brain screen line 0
const char* const STARTING_AUTON = "Left";

// the color active_color() stops the active rollers on: Color::RED or Color::BLUE
const Color TARGET_COLOR = Color::BLUE;

// ---------------------------------------------------------------------------------------------------
// routines
// each one starts with auton_start(), then chains motions off target_heading (the heading it was
// aiming for) rather than the heading the last motion actually exited at
// ---------------------------------------------------------------------------------------------------

// left_autonomous() mirrored: x and headings negated, locked swing sides swapped; y, lift and timeouts are the same
void right_autonomous() {
	auton_start();
	float target_heading = 0;
	claw_set_raised(true);

	driveToPose(0, 2, 0, 400);
	lift_move_by(48, 600);
	active_mg.move_relative(950, 200);
	pros::delay(400);
	lift_move_by(-20);
	driveToPose(0, 37, 0, 500);
	chassis.waitUntilDone();
	target_heading = -90;
	chassis.turnToHeading(target_heading, 500);
	chassis.waitUntilDone();
	driveToPose(-29, 41, target_heading, 500);
	chassis.waitUntilDone();
	pros::delay(300);
	lift_place_pin(-30);
	pros::delay(100);
	// back straight up from where the robot really is and the way it's really facing, so it doesn't steer
	driveRelative(chassis.getPose().theta, -20, 500);
	target_heading -= 45;
	chassis.turnToHeading(target_heading, 650);
	lift_move_by(1.5);
	// driveTo works out its heading from where the robot is when it's called, so let the turn finish first
	chassis.waitUntilDone();
	target_heading = driveTo(-55, -10, 1200);
	chassis.waitUntilDone();
	claw_set_closed(true);
	pros::delay(100);
	lift_move_by(65, 400);
	target_heading = -40;
	chassis.swingToHeading(target_heading, lemlib::DriveSide::LEFT, 850);
	target_heading = driveTo(-42, 40, 1200);
	chassis.waitUntilDone();
	lift_place_pin(-20);
	pros::delay(100);
	target_heading = driveTo(37, 45, 1200, false);
	chassis.waitUntilDone();
	target_heading = chassis.getPose().theta - 135;
	chassis.turnToHeading(target_heading, 400);
	target_heading = driveTo(85, -50, 650);
	chassis.waitUntilDone();
	claw_set_closed(true);
	pros::delay(100);
	target_heading = chassis.getPose().theta - 10;
	chassis.turnToHeading(target_heading, 200);
	lift_move_by(60, 400);
	chassis.waitUntilDone();
	target_heading = chassis.getPose().theta - 103;
	chassis.swingToHeading(target_heading, lemlib::DriveSide::RIGHT, 850);
	chassis.waitUntilDone();
	driveRelative(chassis.getPose().theta, 19, 500);
	chassis.waitUntilDone();
	lift_place_pin(-20);

	(void)target_heading;
}

void left_autonomous() {
	auton_start();
	float target_heading = chassis.getPose().theta;
	//guh?
	claw_set_raised(true);
	// waits up to 1500 ms to get up there, since lift_home would cancel it
	/*
	driveRelative(target_heading, 1, 300);
	lift_move_by(48, 600);
	active_color(1000);
	lift_move_by(-20);
	driveRelative(target_heading, 25, 500);
	//target_heading = driveTo(30, 39, 1200); //40.8
	chassis.waitUntilDone();
	target_heading = 90;
	chassis.turnToHeading(target_heading, 500);
	chassis.waitUntilDone();
	driveToPose(33, 45, target_heading, 500);
	chassis.waitUntilDone();
	pros::delay(200);
	lift_place_pin();
	pros::delay(100);
	// back straight up from where the robot really is and the way it's really facing, so it doesn't steer
	driveRelative(chassis.getPose().theta, -20, 500);
	target_heading += 45;
	chassis.turnToHeading(target_heading, 650);
	lift_move_by(1.5);
	// driveTo works out its heading from where the robot is when it's called, so let the swing finish first
	chassis.waitUntilDone();
	target_heading = driveTo(49, -5, 1200); //47 -17
	chassis.waitUntilDone();
	claw_set_closed(true);
	pros::delay(100);
	lift_move_by(60, 400);
	target_heading = 40;
	chassis.swingToHeading(target_heading, lemlib::DriveSide::RIGHT, 850);
	target_heading = driveTo(41, 41, 1200);
	chassis.waitUntilDone();
	lift_place_pin();
	*/

	/*
	pros::delay(100);
	target_heading += 255;
	chassis.swingToHeading(target_heading, lemlib::DriveSide::LEFT, 1200);
	chassis.waitUntilDone();
	driveToPose(-65, 0, target_heading, 1500);
	*/
	
	
	driveToPose(0, 2, 0, 400);
	lift_move_by(48, 600);
	active_mg.move_relative(950, 200);
	pros::delay(400);
	lift_move_by(-20);
	driveToPose(0, 37, 0, 500);
	//target_heading = driveTo(30, 39, 1200); //40.8
	chassis.waitUntilDone();
	target_heading = 90;
	chassis.turnToHeading(target_heading, 500);
	chassis.waitUntilDone();
	driveToPose(29, 42, target_heading, 500);
	chassis.waitUntilDone();
	pros::delay(300);
	lift_place_pin(-30);
	pros::delay(100);
	// back straight up from where the robot really is and the way it's really facing, so it doesn't steer
	driveRelative(chassis.getPose().theta, -20, 500);
	target_heading += 45;
	chassis.turnToHeading(target_heading, 650);
	lift_move_by(2);
	// driveTo works out its heading from where the robot is when it's called, so let the swing finish first
	chassis.waitUntilDone();
	target_heading = driveTo(50, -9, 1200); //47 -17
	chassis.waitUntilDone();
	claw_set_closed(true);
	pros::delay(100);
	lift_move_by(65, 400);
	target_heading = 37;
	chassis.swingToHeading(target_heading, lemlib::DriveSide::RIGHT, 850);
	target_heading = driveTo(42, 40, 1200); // 41 41
	chassis.waitUntilDone();
	lift_place_pin(-20);
	pros::delay(100);
	target_heading = driveTo(-35, 45, 1200, false); // x -37
	chassis.waitUntilDone();
	target_heading = chassis.getPose().theta + 120;
	chassis.turnToHeading(target_heading, 500);
	pros::delay(200);
	target_heading = driveTo(-76, -18, 1000);
	chassis.waitUntilDone();
	pros::delay(200);
	claw_set_closed(true);
	pros::delay(100);
	target_heading = chassis.getPose().theta + 15;
	chassis.turnToHeading(target_heading, 300);
	lift_move_by(60, 400);
	chassis.waitUntilDone();
	target_heading = chassis.getPose().theta + 115;
	// forced clockwise: with LEFT locked that drives the right side backward; left on AUTO it would take the short way
	// (165 counterclockwise) and drive forward instead
	chassis.swingToHeading(target_heading, lemlib::DriveSide::LEFT, 850,
	                       {.direction = lemlib::AngularDirection::CW_CLOCKWISE});
	chassis.waitUntilDone();
	driveRelative(chassis.getPose().theta, 19, 500);
	chassis.waitUntilDone();
	lift_place_pin(-20);

	
	
	(void)target_heading;
}

// programming skills: the controller's programming skills option runs this for 60 s, then disables the robot, so
// whatever is still running at 60 s gets cut off. Set STARTING_AUTON to "Skills" before a skills run, and back to
// "Left" or "Right" for matches
void skills_autonomous() {
	auton_start();
	float target_heading = 0;
	claw_set_raised(true);

	driveToPose(0, 2, 0, 400);
	lift_move_by(48, 600);
	active_mg.move_relative(950, 200);
	pros::delay(400);
	lift_move_by(-20);
	driveToPose(0, 37, 0, 500);
	//target_heading = driveTo(30, 39, 1200); //40.8
	chassis.waitUntilDone();
	target_heading = 90;
	chassis.turnToHeading(target_heading, 500);
	chassis.waitUntilDone();
	driveToPose(29, 45, target_heading, 500);
	chassis.waitUntilDone();
	pros::delay(300);
	lift_place_pin(-30);
	pros::delay(100);
	// back straight up from where the robot really is and the way it's really facing, so it doesn't steer
	driveRelative(chassis.getPose().theta, -20, 500);
	target_heading += 45;
	chassis.turnToHeading(target_heading, 650);
	lift_move_by(2);
	// driveTo works out its heading from where the robot is when it's called, so let the swing finish first
	chassis.waitUntilDone();
	target_heading = driveTo(49, -5, 1200); //47 -17
	chassis.waitUntilDone();
	claw_set_closed(true);
	pros::delay(100);
	lift_move_by(60);
	target_heading = 40;
	chassis.swingToHeading(target_heading, lemlib::DriveSide::RIGHT, 850);
	target_heading = driveTo(42, 40, 1200); // 41 41
	chassis.waitUntilDone();
	lift_place_pin(-20);
	pros::delay(100);
	driveRelative(chassis.getPose().theta, -10, 400);
	chassis.waitUntilDone();
	target_heading = -20;
	chassis.turnToHeading(target_heading, 400);
	chassis.waitUntilDone();
	// max speed 80 (of 127), so the distance sensor catches the pin at the same spot every run
	target_heading = driveTo(50, 110, 1500, true, 80);
	claw_grab_pin(1500);
	// give the claw time to close on the pin, then raise the lift 20 while the drive keeps going (doesn't wait)
	pros::delay(150);
	lift_move_by(20);
	chassis.waitUntilDone();
	target_heading = 180;
	chassis.turnToHeading(target_heading, 500);


	// moves go here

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

// STARTING_AUTON (top of this file) picks which one runs
const Auton autons[] = {
	{"Left", left_autonomous},
	{"Right", right_autonomous},
	{"Skills", skills_autonomous},
	{"None", no_autonomous},
};
constexpr int auton_count = sizeof(autons) / sizeof(autons[0]);

std::atomic<int> selected_auton{0};

void auton_selector_init() {
	// start on STARTING_AUTON; a name that isn't in the list leaves the first entry selected
	for (int i = 0; i < auton_count; i++) {
		if (std::strcmp(autons[i].name, STARTING_AUTON) == 0) {
			selected_auton.store(i);
		}
	}
	pros::lcd::print(0, "Auton: %s", autons[selected_auton.load()].name);
}

void run_selected_auton() {
	autons[selected_auton.load()].run();
}
