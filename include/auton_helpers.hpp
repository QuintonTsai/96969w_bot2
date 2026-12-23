#pragma once

#include "lemlib/api.hpp"

// call at the start of every auton routine: zeroes the pose, closes the claw and sets the drive to hold, so each motion
// stops where LemLib ends it instead of coasting into the next one
// also re-zero any mechanism sensors here; a zero taken in initialize() is off if the program was
// started with a mechanism raised
void auton_start();

// pose offset from the robot's current position, in the frame of heading_deg; distances in cm
// early-exited motions leave the robot a few degrees off, so callers pass the heading it was aiming for
lemlib::Pose relativePose(float heading_deg, float forward_cm, float right_cm, float turn_deg);

// drive straight distance_cm along heading_deg from wherever the robot is now (negative backs up), ending facing
// heading_deg; distances in cm. To back straight up from where the robot really is and the way it's really facing:
// driveRelative(chassis.getPose().theta, -20, 500);
// lower min_speed for a precise stop, keep it high to exit early at speed and flow into the next move
void driveRelative(float heading_deg, float distance_cm, int timeout, float max_speed = 127, float min_speed = 100);

// drive straight to the exact field spot (x_cm, y_cm), ending up facing heading_deg; same X / Y as the brain screen,
// with (0, 0) where the robot was when auton_start() ran, +Y the way it was facing then and +X to its right
// drives forward if the spot is ahead along heading_deg and backward if it's behind, so a backup is just a spot behind
// lower min_speed for a precise stop, keep it high to exit early at speed and flow into the next move
void driveToPose(float x_cm, float y_cm, float heading_deg, int timeout, float max_speed = 127, float min_speed = 100);

// LemLib moveToPoint to the field spot (x_cm, y_cm), the X / Y the brain screen shows; (0, 0) is where the robot was
// when auton_start() ran, +Y is the way it was facing then and +X is to its right. It steers at the spot the whole way
// and ends facing however it drove in
// the rest is moveToPoint's own: forwards = false backs up to the spot, and like it this doesn't wait
// returns the heading it'll end facing (the way from where it is to the spot, flipped when backing up), within 180 of
// where it faces now like target_heading, so the next turn can build on it: target_heading = driveTo(...);
float driveTo(float x_cm, float y_cm, int timeout, bool forwards = true, float max_speed = 127, float min_speed = 0);

// LemLib turnToPoint, in cm like driveTo: turn in place to face the field spot (x_cm, y_cm); forwards = false points the
// back at it instead. Doesn't wait
// returns the heading it'll end facing, like driveTo, so: target_heading = turnTo(...);
float turnTo(float x_cm, float y_cm, int timeout, bool forwards = true, float max_speed = 127);

// drive one curved path to a spot forward_cm ahead and right_cm to the right of where the robot is now (negative
// right_cm is left), ending up facing heading_deg (like turnToHeading); distances in cm
// forward/right are measured from the way the robot is actually facing when this is called
// lead shapes the curve: 0 heads straight at the spot and turns at the end, bigger values swing out wider (0.3-0.7)
// min_speed defaults to 0 so it settles on the spot, e.g. to grab something there; raise it to flow into the next move
void curveRelative(float heading_deg, float forward_cm, float right_cm, int timeout, float lead = 0.5,
                   float max_speed = 127, float min_speed = 0);

// drive along a circle of radius_cm (measured to the robot's center) until the robot faces heading_deg; turns right if
// heading_deg is clockwise of where it's facing now, left otherwise; unlike curveRelative it curves the whole way, but
// where it ends up is set by the radius and heading, not picked directly
// forwards = true drives forward, false backward; slows down near the end so it doesn't overshoot
// waits until it's done (like lift_home), so no chassis.waitUntilDone() is needed after it
void arcTurn(float heading_deg, float radius_cm, int timeout, bool forwards = true, float max_speed = 100);

// end up at a spot forward_cm ahead and right_cm to the right of where the robot is now (negative right_cm is left;
// forward/right measured from the way it's facing when this is called), facing heading_deg; distances in cm
// one arc can't hit a spot and a heading both, so this drives straight first and then arcs (or arcs and then drives
// straight, if the spot is more to the side than the turn alone reaches), working out the straight part and the radius
// negative forward_cm drives the whole thing backward
// right_cm has to be on the side the robot swings toward: the side it's turning toward when driving forward, the
// opposite side when driving backward (backing up while turning left swings it to the right); if the spot can't be
// reached that way, it shows a message on brain screen line 6 and doesn't move
// waits until it's done, so no chassis.waitUntilDone() is needed after it; timeout covers the whole thing
void curveTo(float heading_deg, float forward_cm, float right_cm, int timeout, float max_speed = 100);

// chassis.waitUntil() in cm: wait until the motion that's running has driven distance_cm (counted from where it
// started, forward or backward alike), or until it ends, whichever comes first; then the next line runs while the
// robot keeps driving. Only for drives; for turns and swings use chassis.waitUntil(degrees)
// e.g. close the claw 76 cm into a drive: driveTo(48, 113, 1000); waitUntilCm(76); claw_set_closed(true);
void waitUntilCm(float distance_cm);
