#include "robot.hpp"
#include <cmath>

// TODO new bot: every port, cartridge and measurement below was copied from the old bot; check each one

pros::Controller master(pros::E_CONTROLLER_MASTER);

// negative port = reversed motor
pros::MotorGroup right_mg({19, -20}, pros::v5::MotorGears::blue); // TODO ports
pros::MotorGroup left_mg({-17, 18}, pros::v5::MotorGears::blue); // TODO ports
pros::Imu imu(1);                                               // TODO port

// the two lift motors face each other, so one is reversed; if the lift fights itself, swap which is negative
pros::MotorGroup lift_mg({11, -12}, pros::v5::MotorGears::red); // TODO ports

// rotation sensor on the lift; lift.cpp reads the lift's position from it instead of the motor encoders, which reset
// if a motor loses power for a moment. If the Lift sensor reading on the brain screen goes down as the lift goes up,
// make the port negative (-5)
pros::Rotation lift_rotation(-5);

// if R2 spins the intake the wrong way, make the port negative (-15)
pros::Motor intake_motor(-13, pros::v5::MotorGears::green);

// the active rollers: port 2 and port 6, which spins the opposite way, so one is reversed. If LEFT spins them the
// wrong way, flip both signs ({2, -6}); if the two fight each other, flip just port 6's
// TODO cartridge: green (200 rpm) assumed for both, change to red/blue if that's what's in them
pros::MotorGroup active_mg({-2, 6}, pros::v5::MotorGears::green);

// color sensors (V5 Optical Sensors) on ports 3 and 4, used by active_color() (auton) to stop the active rollers on red or
// blue (src/active.cpp); either one seeing the color counts. Their hue and proximity show on brain screen line 7
pros::Optical color_sensor_3(3);
pros::Optical color_sensor_4(4);

// distance sensor (V5 Distance Sensor) on port 7, looking into the claw: claw_grab_pin() (auton, src/claw.cpp) closes the
// claw once it reads a pin there. Its reading (mm) shows on brain screen line 4
pros::Distance claw_distance(7);

// claw pistons on the brain's 3-wire (ADI) ports
pros::adi::DigitalOut claw_grip('A');  // opens/closes the claw
pros::adi::DigitalOut claw_raise('B'); // raises/lowers the claw

// limit switch the lift presses when it's all the way down
pros::adi::DigitalIn lift_limit('C');

lemlib::Drivetrain drivetrain(&left_mg, &right_mg,
                              TRACK_WIDTH_IN,             // track width, set in robot.hpp
                              lemlib::Omniwheel::NEW_325, // TODO wheel size
                              450,                        // TODO wheel rpm after external gearing
                              2);                         // horizontalDrift, 2 for all omnis, 8 with traction wheels

// tracking wheels on rotation sensors; a negative port reverses the sensor
// if X/Y on the brain screen counts the wrong way when you push the robot, negate that port
pros::Rotation vertical_rotation(16);    // front (forward/back) tracking wheel
pros::Rotation horizontal_rotation(15); // sideways tracking wheel

// offset = distance from the tracking center (center of rotation) to the wheel, in inches
// vertical wheel: + if right of center, - if left; horizontal wheel: + if in front of center, - if behind
// 2.25" wheels (no LemLib preset for this size, so the diameter is written directly)
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_rotation, 2.25, -3.5); // 3.5" left of center
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_rotation, 2.25, 0.2); // 0.2" in front of center (measured 3.25, but spin tests say 0.2)

// tracking wheels off for now: with nullptr LemLib works out X/Y from the drive motors (and the heading from the IMU), so
// it depends on the wheel size and rpm in drivetrain above, and can't see wheel slip or being pushed sideways
// to turn them back on, swap in the commented-out values
lemlib::OdomSensors sensors(nullptr, // &vertical_tracking_wheel,   // vertical tracking wheel
                            nullptr, // no second vertical tracking wheel
                            nullptr, // &horizontal_tracking_wheel, // horizontal tracking wheel
                            nullptr, // no second horizontal tracking wheel
                            &imu);

// TODO retune: these were tuned on the old bot; they're a starting point, not right for a new one
lemlib::ControllerSettings lateral_controller(8.2, // proportional gain (kP)
                                              0,   // integral gain (kI)
                                              35,  // derivative gain (kD)
                                              3,   // integral anti windup range
                                              1,   // small error range, in inches
                                              100, // small error range timeout, in ms
                                              3,   // large error range, in inches
                                              200, // large error range timeout, in ms
                                              20); // maximum acceleration (slew)

lemlib::ControllerSettings angular_controller(2.12,  // proportional gain (kP)
                                              0.082, // integral gain (kI)
                                              12,    // derivative gain (kD)
                                              3,     // integral anti windup range
                                              1,     // small error range, in degrees
                                              100,   // small error range timeout, in ms
                                              3,     // large error range, in degrees
                                              200,   // large error range timeout, in ms
                                              0);    // maximum acceleration (slew)

// input curve for throttle input during driver control
// the deadband has to be bigger than the sticks' drift at rest, or the drift gets boosted up to the minimum output
// and the robot creeps with the sticks let go; check the Sticks line on the brain screen and raise it if needed
lemlib::ExpoDriveCurve throttle_curve(3,      // joystick deadband out of 127
                                      10,     // minimum output where drivetrain will move out of 127
                                      1.019); // expo curve gain

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steer_curve(3,      // joystick deadband out of 127
                                   10,     // minimum output where drivetrain will move out of 127
                                   1.019); // expo curve gain

lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors, &throttle_curve, &steer_curve);

double backed_up_cm(lemlib::Pose from) {
	lemlib::Pose pose = chassis.getPose();
	float heading_rad = lemlib::degToRad(from.theta);
	// LemLib works in inches
	return -2.54 * ((pose.x - from.x) * std::sin(heading_rad) + (pose.y - from.y) * std::cos(heading_rad));
}
