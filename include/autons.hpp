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
extern pros::Distance rightSideDistanceSensor2;
extern pros::Distance leftClawDistance;
extern pros::Distance rightClawDistance;
extern pros::Optical sideToggleOptical;

enum class AllianceColor { Red, Blue };
enum class OpticalColor { Unknown, Red, Yellow, Blue };
OpticalColor classifyOpticalHue(double hue);

// auton routines
void twoStackAWP();
void twoStack();
void threeStack();
void auto_Side_Toggle(AllianceColor targetColor);
enum class StackSearchDirection { Left, Right };
bool turnToStack(StackSearchDirection direction);
// Heading and tolerance are in LemLib field degrees.
bool turnToStack(StackSearchDirection direction, double heading, double headingTolerance);
bool alignByClawDistance();
void toggleDriveSequence();
void old_autonskills();
void autonskills2();
// Target gap is measured from the drivetrain turn center. Success requires a final gap within 5 mm.
// Negative travel drives backward. Target heading is parallel to the wall, in LemLib degrees.
bool TestWallFollow(float targetGapMm, float travelInches, pros::Distance& sensor, float targetHeading);
// Pass the front and rear right-facing sensors in that order, mounted 8 inches apart.
// Positive seconds drive forward. Negative seconds drive backward.
// Returns true if the run finishes and both readings are within 5 mm of the gap.
bool TestTwoDSensoredWallFollow(pros::Distance& frontSensor, pros::Distance& rearSensor,
                               float travelSeconds, float targetGapMm);
void fast_near_goal();
void pickupTask();
void fast_far_goal();
void trial_skills();
void start_intake_pick_up(int stage = 2);
// Starts matchload prep and pickup without blocking driver control.
void start_driver_intake_pick_up();
void update_intake_pick_up();
void cancel_intake_pick_up();
bool intake_pick_up_active();
void match_load_ready();
