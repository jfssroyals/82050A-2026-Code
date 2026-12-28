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
bool old_autonskills();
void autonskills2();
// Pass two right-facing distance sensors to measure the gap.
// wallHeadingDeg is the LemLib heading parallel to the wall, in degrees.
// Positive milliseconds drive forward. Negative milliseconds drive backward.
// Steering gains are turn command per millimeter of gap error and per radian of angle error.
// Returns true if the run finishes and both readings are within 5 mm of the gap.
bool TwoDSensorWallFollow(pros::Distance& frontSensor, pros::Distance& rearSensor,
                         int travelMs, float targetGapMm, float wallHeadingDeg,
                         float turnPerMm, float turnPerRadian);
void fast_near_goal();
// Starts the requested scoring stage. Call lift.updatePositionMove() while it moves.
bool liftToStage(Lift& targetLift, int stage);
void pickupTask();
void fast_far_goal();
void trial_skills();
void start_intake_pick_up();
// Starts matchload prep and pickup without blocking driver control.
void start_driver_intake_pick_up();
void update_intake_pick_up();
void cancel_intake_pick_up();
bool intake_pick_up_active();
void match_load_ready();
