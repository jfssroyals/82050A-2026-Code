#pragma once

#include <cstdint>

#include "lemlib/api.hpp"
#include "lift.hpp"
#include "claw.hpp"
#include "intake.hpp"
#include "wrist.hpp"
#include "pros/optical.hpp"

// global objects defined in main.cpp
extern pros::Controller controller;
extern lemlib::Chassis chassis;
extern Claw claw;
extern Lift lift;
extern Wrist wrist;
extern Intake intake;
extern pros::Distance distanceSensor;
extern pros::Distance objectSensor;
extern pros::Distance rightSideDistanceSensor;
extern pros::Distance frontDistanceSensor;
extern pros::Distance leftClawDistance;
extern pros::Distance rightClawDistance;

namespace pdStackPickup {
// Starts closing the claw on approach and returns true after confirming pickup.
bool run(pros::Distance& leftSensor, pros::Distance& rightSensor);
}
extern pros::Optical sideToggleOptical;  

enum class AllianceColor { Red, Blue };
enum class OpticalColor { Unknown, Red, Yellow, Blue };
OpticalColor classifyOpticalHue(double hue);

// test functions
void l_move();
void turntTest();
void moveTest();
// auton routines
void twoStackAWP();
void twoStack();
void threeStack();
void new_three_stack();
void three_stack_mirrored();
void auto_Side_Toggle(AllianceColor targetColor);
enum class StackSearchDirection { Left, Right };

//confusion for the beow 2:
bool turnToStack(StackSearchDirection direction);
bool turnToStack(StackSearchDirection direction, double heading, double headingTolerance);

bool alignByClawDistance();
void toggleDriveSequence();
void autonskills2();
void fast_near_goal();
// Starts the requested scoring stage. Call lift.updatePositionMove() while it moves.
bool liftToStage(Lift& targetLift, int stage);
void pickupTask();
void start_intake_pick_up();
// Starts matchload prep and pickup without blocking driver control.
void start_driver_intake_pick_up();
void update_intake_pick_up();
void cancel_intake_pick_up();
bool intake_pick_up_active();
