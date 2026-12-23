#include "auton_helpers.hpp"
#include "claw.hpp"
#include "lift.hpp"
#include "robot.hpp"
#include <cmath>

void auton_start() {
	chassis.setPose(0, 0, 0);
	left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	// the lift starts every match all the way down, so this corrects a zero taken with it raised
	lift_zero();
	// every auton starts with the claw closed; claw_set_closed also tells the R1 toggle, so driver control stays in sync
	claw_set_closed(true);
}

// LemLib heading is clockwise from +Y, so forward is (sin, cos) and right is (cos, -sin)
lemlib::Pose relativePose(float heading_deg, float forward_cm, float right_cm, float turn_deg) {
	// LemLib works in inches
	float forward_in = forward_cm / 2.54f;
	float right_in = right_cm / 2.54f;
	lemlib::Pose pose = chassis.getPose();
	float heading_rad = lemlib::degToRad(heading_deg);
	return lemlib::Pose(pose.x + forward_in * std::sin(heading_rad) + right_in * std::cos(heading_rad),
	                    pose.y + forward_in * std::cos(heading_rad) - right_in * std::sin(heading_rad),
	                    heading_deg + turn_deg);
}

void driveRelative(float heading_deg, float distance_cm, int timeout, float max_speed, float min_speed) {
	lemlib::Pose target = relativePose(heading_deg, distance_cm, 0, 0);
	chassis.moveToPose(target.x, target.y, heading_deg, timeout,
	                   {.forwards = distance_cm >= 0, .lead = 0, .maxSpeed = max_speed, .minSpeed = min_speed});
}

void driveToPose(float x_cm, float y_cm, float heading_deg, int timeout, float max_speed, float min_speed) {
	// LemLib works in inches
	float x = x_cm / 2.54f;
	float y = y_cm / 2.54f;
	// drive forward if the spot is ahead along heading_deg, backward if it's behind
	lemlib::Pose pose = chassis.getPose();
	float heading_rad = lemlib::degToRad(heading_deg);
	bool forwards = (x - pose.x) * std::sin(heading_rad) + (y - pose.y) * std::cos(heading_rad) >= 0;
	chassis.moveToPose(x, y, heading_deg, timeout,
	                   {.forwards = forwards, .lead = 0, .maxSpeed = max_speed, .minSpeed = min_speed});
}

// the heading the robot faces when it points at (x, y) inches from where it is now (its back, if !forwards)
static float headingTo(float x, float y, bool forwards) {
	lemlib::Pose pose = chassis.getPose();
	// heading is clockwise from +Y, so the way to the spot is atan2(dx, dy); backing up faces the other way
	float heading = lemlib::radToDeg(std::atan2(x - pose.x, y - pose.y));
	if (!forwards) {
		heading += 180;
	}
	// LemLib's heading keeps counting past 360 (and arcTurn / curveTo rely on that), so give it as the same direction
	// within 180 of the way the robot faces now
	return pose.theta + std::remainder(heading - pose.theta, 360.0f);
}

float driveTo(float x_cm, float y_cm, int timeout, bool forwards, float max_speed, float min_speed) {
	// LemLib works in inches
	float x = x_cm / 2.54f;
	float y = y_cm / 2.54f;
	float heading = headingTo(x, y, forwards);
	chassis.moveToPoint(x, y, timeout, {.forwards = forwards, .maxSpeed = max_speed, .minSpeed = min_speed});
	return heading;
}

float turnTo(float x_cm, float y_cm, int timeout, bool forwards, float max_speed) {
	// LemLib works in inches
	float x = x_cm / 2.54f;
	float y = y_cm / 2.54f;
	float heading = headingTo(x, y, forwards);
	chassis.turnToPoint(x, y, timeout, {.forwards = forwards, .maxSpeed = (int)max_speed});
	return heading;
}

void curveRelative(float heading_deg, float forward_cm, float right_cm, int timeout, float lead, float max_speed,
                   float min_speed) {
	// the offsets are measured from the way the robot is facing right now
	lemlib::Pose target = relativePose(chassis.getPose().theta, forward_cm, right_cm, 0);
	chassis.moveToPose(target.x, target.y, heading_deg, timeout,
	                   {.forwards = forward_cm >= 0, .lead = lead, .maxSpeed = max_speed, .minSpeed = min_speed});
}

// drive motors are blue cartridges, so move_velocity tops out at 600 rpm
constexpr float DRIVE_MAX_RPM = 600;
// arcTurn eases off over its last ARC_SLOW_DEG degrees, down to ARC_MIN_SPEED (out of 127), so it doesn't overshoot
constexpr float ARC_SLOW_DEG = 20;
constexpr float ARC_MIN_SPEED = 30;
// curveTo gives each straight part about the time it needs, CURVE_STRAIGHT_BASE_MS plus CURVE_STRAIGHT_MS_PER_CM per
// cm, instead of the whole timeout: a short LemLib drive can spend all its time settling on the target, which would
// leave no time for the arc. Raise them if the straight parts get cut short
constexpr int32_t CURVE_STRAIGHT_BASE_MS = 200;
constexpr int32_t CURVE_STRAIGHT_MS_PER_CM = 10;

void arcTurn(float heading_deg, float radius_cm, int timeout, bool forwards, float max_speed) {
	// a LemLib motion still running would fight over the drive motors, so let it finish first
	// (only if one is running: waitUntilDone() never returns if no LemLib motion has run yet this program)
	if (chassis.isInMotion()) {
		chassis.waitUntilDone();
	}

	float radius_in = radius_cm / 2.54f;
	// dir: +1 turns clockwise (right), -1 counterclockwise (left)
	float dir = heading_deg >= chassis.getPose().theta ? 1 : -1;
	float v = forwards ? 1 : -1;
	// on an arc the outside wheels cover (radius + half the track) and the inside ones (radius - half the track), so
	// each side runs at the center's speed plus or minus this fraction of it
	float k = dir * TRACK_WIDTH_IN / 2 / radius_in;
	float left = v + k;
	float right = v - k;
	// scale so the faster side runs at the full requested speed
	float scale = 1 / std::fmax(std::fabs(left), std::fabs(right));
	left *= scale;
	right *= scale;

	uint32_t start = pros::millis();
	while (pros::millis() - start < (uint32_t)timeout) {
		// degrees still to turn; LemLib's heading keeps counting past 360, like target_heading, so no wrapping needed
		float remaining = (heading_deg - chassis.getPose().theta) * dir;
		if (remaining <= 1) {
			break;
		}
		float speed = max_speed;
		if (remaining < ARC_SLOW_DEG) {
			speed = ARC_MIN_SPEED + (max_speed - ARC_MIN_SPEED) * remaining / ARC_SLOW_DEG;
		}
		float rpm = speed / 127 * DRIVE_MAX_RPM;
		left_mg.move_velocity(left * rpm);
		right_mg.move_velocity(right * rpm);
		pros::delay(10);
	}
	// hold brake (set in auton_start) stops it where it is
	left_mg.brake();
	right_mg.brake();
}

void curveTo(float heading_deg, float forward_cm, float right_cm, int timeout, float max_speed) {
	// waitUntilDone() never returns if no LemLib motion has run yet this program, so only wait if one is running
	if (chassis.isInMotion()) {
		chassis.waitUntilDone();
	}
	int32_t deadline = pros::millis() + timeout;
	auto time_left = [&]() { return std::max<int32_t>(0, deadline - (int32_t)pros::millis()); };
	auto straight_time = [&](float cm) {
		return std::min<int32_t>(time_left(), CURVE_STRAIGHT_BASE_MS + (int32_t)(cm * CURVE_STRAIGHT_MS_PER_CM));
	};

	float start_heading = chassis.getPose().theta;
	float turn_deg = heading_deg - start_heading;
	// a backward curve is a forward one mirrored front to back, which also flips which way it turns; plan it as the
	// forward one and drive it backward
	bool forwards = forward_cm >= 0;
	float forward = std::fabs(forward_cm);
	float plan_turn_deg = forwards ? turn_deg : -turn_deg;
	// mirror a left turn into a right one, so the math below only has to handle turning right
	float side = plan_turn_deg >= 0 ? 1 : -1;
	float turn = lemlib::degToRad(std::fabs(turn_deg));
	float right = right_cm * side;
	float s = std::sin(turn);
	float c = 1 - std::cos(turn);

	// straight first, then an arc just big enough to cover the sideways distance while turning
	float radius = right / c;
	float straight_before = forward - radius * s;
	float straight_after = 0;
	if (straight_before < 0) {
		// the spot is too far to the side for that: arc first, then straight along the final heading
		straight_before = 0;
		radius = (forward * s - right * std::cos(turn)) / c;
		straight_after = (right - radius * c) / s;
	}

	if (std::fabs(turn_deg) < 1 || std::fabs(turn_deg) > 179 || right <= 0 || radius <= 0) {
		// start_heading shows where the robot was actually facing, which is usually what's off
		pros::lcd::print(6, "curveTo %.1f, %.1f: %.0f->%.0f can't", forward_cm, right_cm, start_heading, heading_deg);
		return;
	}

	// v: +1 drives the straight parts forward, -1 backward
	float v = forwards ? 1 : -1;
	if (straight_before > 0.5) {
		driveRelative(start_heading, v * straight_before, straight_time(straight_before), max_speed);
		chassis.waitUntilDone();
	}
	arcTurn(heading_deg, radius, time_left(), forwards, max_speed);
	if (straight_after > 0.5) {
		driveRelative(heading_deg, v * straight_after, straight_time(straight_after), max_speed);
		chassis.waitUntilDone();
	}
}

void waitUntilCm(float distance_cm) {
	// LemLib works in inches
	chassis.waitUntil(distance_cm / 2.54f);
}
