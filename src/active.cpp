#include "active.hpp"
#include "autons.hpp"
#include "robot.hpp"

// the rollers run at a set speed (rpm), not a set power, so both motors turn at the same rate even if one has more
// friction or load; this needs the cartridge in robot.cpp to match what's really in each motor
// green cartridges top out at 200 rpm (red 100, blue 600)
// ACTIVE_RPM: how fast LEFT runs the rollers; 200 is a green cartridge's top speed. If one roller still lags under
// load, take it a little under the top speed (e.g. 190) so both can keep up
constexpr int ACTIVE_RPM = 200;
// ACTIVE_SEEK_RPM: how fast Y spins them while it looks for the color; lower it if they stop past the color, raise it
// if it's too slow
constexpr int ACTIVE_SEEK_RPM = 125;
// ACTIVE_SEEK_TIMEOUT_MS: Y gives up and stops after this long without seeing the color
constexpr uint32_t ACTIVE_SEEK_TIMEOUT_MS = 3000;

// hue ranges (0-360) that count as red and blue. To tune: hold each color in front of the sensor and read the hue on
// brain screen line 7, then set the range around it
// red wraps around 0, so it counts if the hue is at least RED_HUE_LOW or at most RED_HUE_HIGH
constexpr double RED_HUE_LOW = 340;
constexpr double RED_HUE_HIGH = 25;
constexpr double BLUE_HUE_LOW = 190;
constexpr double BLUE_HUE_HIGH = 250;
// COLOR_MIN_PROXIMITY: something has to be at least this close (0-255, higher is closer, also on line 7) to count, so
// the sensor doesn't react to the background; lower it if it misses the color, raise it if it stops on nothing
constexpr int COLOR_MIN_PROXIMITY = 100;

// whether this color sensor sees TARGET_COLOR right now
static bool sensor_sees_target_color(pros::Optical& sensor) {
	if (sensor.get_proximity() < COLOR_MIN_PROXIMITY) {
		return false;
	}
	double hue = sensor.get_hue();
	if (TARGET_COLOR == Color::RED) {
		return hue >= RED_HUE_LOW || hue <= RED_HUE_HIGH;
	}
	return hue >= BLUE_HUE_LOW && hue <= BLUE_HUE_HIGH;
}

// whether either color sensor (port 3 or 4) sees TARGET_COLOR right now
static bool sees_target_color() {
	return sensor_sees_target_color(color_sensor_3) || sensor_sees_target_color(color_sensor_4);
}

void active_init() {
	// full brightness, so the colors read the same in any room lighting
	color_sensor_3.set_led_pwm(100);
	color_sensor_4.set_led_pwm(100);
	// brake: the rollers stop quickly when stopped, but can still be turned by hand
	active_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
}

void active_run(int rpm) {
	active_mg.move_velocity(rpm);
}

void active_stop() {
	active_mg.brake();
}

bool active_color(uint32_t timeout) {
	uint32_t start = pros::millis();
	active_mg.move_velocity(ACTIVE_SEEK_RPM);
	bool found = false;
	while (pros::millis() - start < timeout) {
		if (sees_target_color()) {
			found = true;
			break;
		}
		pros::delay(10);
	}
	active_mg.brake();
	return found;
}

void active_update() {
	// on: LEFT has the rollers running; seeking: Y is spinning them until the color; seek_start: when Y was tapped
	static bool on = false;
	static bool seeking = false;
	static uint32_t seek_start = 0;

	if (master.get_digital_new_press(DIGITAL_LEFT)) {
		// during Y, LEFT just stops it
		if (seeking) {
			seeking = false;
		} else {
			on = !on;
		}
	}
	if (master.get_digital_new_press(DIGITAL_Y)) {
		seeking = !seeking;
		on = false;
		seek_start = pros::millis();
	}
	if (seeking && (sees_target_color() || pros::millis() - seek_start >= ACTIVE_SEEK_TIMEOUT_MS)) {
		seeking = false;
	}

	if (seeking) {
		active_mg.move_velocity(ACTIVE_SEEK_RPM);
	} else if (on) {
		active_mg.move_velocity(ACTIVE_RPM);
	} else {
		active_mg.brake();
	}
}
