#pragma once

// auton routines and the STARTING_AUTON setting that picks one, in src/autons.cpp
// to add a routine: write the function in autons.cpp and add it to the `autons` list there

// select STARTING_AUTON and show it on brain screen line 0
void auton_selector_init();

// run whichever routine is selected
void run_selected_auton();

// red or blue, for TARGET_COLOR
enum class Color { RED, BLUE };
// the color active_color() stops the active rollers on (src/active.cpp); set at the top of autons.cpp
extern const Color TARGET_COLOR;
