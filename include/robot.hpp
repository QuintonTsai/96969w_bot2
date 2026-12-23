#pragma once

#include "main.h"
#include "lemlib/api.hpp"

// every motor, sensor and the LemLib chassis, defined in src/robot.cpp
// add new mechanisms' motors and sensors here (extern) and in robot.cpp (definition)

extern pros::Controller master;

// distance between the left and right wheels, in inches; used by LemLib (robot.cpp) and arcTurn (auton_helpers.cpp)
constexpr float TRACK_WIDTH_IN = 11.75; // TODO measure on the new bot

extern pros::MotorGroup left_mg;
extern pros::MotorGroup right_mg;
extern pros::Imu imu;
extern pros::Rotation vertical_rotation;
extern pros::Rotation horizontal_rotation;

extern pros::MotorGroup lift_mg;
extern pros::Rotation lift_rotation;
extern pros::adi::DigitalIn lift_limit;
extern pros::Motor intake_motor;
extern pros::MotorGroup active_mg;
extern pros::Optical color_sensor_3;
extern pros::Optical color_sensor_4;
extern pros::Distance claw_distance;
extern pros::adi::DigitalOut claw_grip;
extern pros::adi::DigitalOut claw_raise;

extern lemlib::Chassis chassis;

// how far the robot has backed up since it was at from, in cm, along the way it was facing then (negative is ahead)
double backed_up_cm(lemlib::Pose from);
