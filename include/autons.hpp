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
extern pros::Distance leftSideDistanceSensor;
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
// Travel along the starting heading. Use reverse for backward travel.
struct WallFollow {
    float inches;
    float gapMm = 108;
    bool reverse = false;
};

// Stops the drive on exit. False means the requested travel was interrupted.
bool followRightWall(WallFollow options);
bool followLeftWall(WallFollow options);
// Drive forward using either side sensor. Success means the final gap is within 5 mm.
bool TestWallFollow(float targetGapMm, float travelInches, pros::Distance& sensor);
void fast_near_goal();
void pickupTask();
void fast_far_goal();
void trial_skills();
void start_intake_pick_up(int stage = 2);
// Nonblocking driver-control interface to the same pickup sequence.
void update_intake_pick_up();
void cancel_intake_pick_up();
bool intake_pick_up_active();
void match_load_ready();
