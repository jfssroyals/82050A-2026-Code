#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "autons.hpp"
#include "constants.hpp"
#include "lift.hpp"
#include "claw.hpp"
#include "intake.hpp"
#include "pros/rtos.hpp"
#include "wrist.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

extern pros::Distance sideDistanceSensor;
extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;

// extern pros::Distance distanceSensor; // Uncomment with the auto-close block below.

namespace {
int intakePickupStep = 0; // 0 idle, 1 detecting, 2 gripping, 3 raising, 4 flipping, 5 lowering, 6 settling.
bool intakePickupTracking = false;
std::uint32_t intakePickupStepStartedMs = 0;
void update_intake_pick_up(std::uint32_t detectionHoldMs, bool latchDetection);

// Positive X decreases the distance to the wall on the robot's right at heading 0.
constexpr int wallDistanceToXSign = -1;

int readStableWallDistanceMm() {
    int samples[5];
    for (int i = 0; i < 5; ++i) {
        if (i > 0) pros::delay(25);
        samples[i] = sideDistanceSensor.get();
        if (samples[i] == PROS_ERR || samples[i] <= 0 || samples[i] == 9999) return PROS_ERR;
    }

    std::sort(samples, samples + 5);
    return samples[4] - samples[0] <= 15 ? samples[2] : PROS_ERR;
}

void correctXFromWall(int baselineWallDistance) {
    if (baselineWallDistance == PROS_ERR) return;

    const auto pose = chassis.getPose();
    if (!std::isfinite(pose.theta) || std::abs(std::remainder(pose.theta, 360.0)) > 5.0) return;

    const int wallDistance = readStableWallDistanceMm();
    if (wallDistance == PROS_ERR) return;

    const float measuredX = wallDistanceToXSign * (wallDistance - baselineWallDistance) / 25.4f;
    chassis.setPose(measuredX, pose.y, pose.theta);
}
}

bool intake_pick_up_active() { return intakePickupStep != 0; }

void cancel_intake_pick_up() {
    if (!intake_pick_up_active()) return;
    intake.stop();
    lift.stop();
    intakePickupStep = 0;
}

void autonskills() {
    // run auton2() for auton skills
    // auton2();

    // // Approach the loader in auton2's coordinate frame before resetting odometry.
    // chassis.moveToPose(-23, 69, 180, 10000, {.forwards = false, .maxSpeed = 50});
    // chassis.waitUntilDone();
    chassis.setPose(0, 0, 0);
    const int baselineWallDistance = readStableWallDistanceMm();


    // Near Goal Matcalshload Code

    start_intake_pick_up();
    const auto detectionStart = pros::millis();
    while (intakePickupStep == 1 &&
           (intakePickupTracking || pros::millis() - detectionStart < 10000U)) {
        update_intake_pick_up(1000U, true);
        if (intakePickupStep == 1) pros::delay(10);
    }
    if (intakePickupStep == 1) {
        cancel_intake_pick_up();
        return;
    }
    // Go backwards and turn to face the goal
    chassis.moveToPoint(0, 15.5, 10000);
    while (intake_pick_up_active()) {
        update_intake_pick_up();
        pros::delay(10);
    }
    chassis.waitUntilDone();

    chassis.turnToHeading(-90, 10000);
    chassis.waitUntilDone();

    // Raise the lift to score while driving into the goal.
    chassis.arcade(90, 0);
    lift.manual(127);
    pros::delay(1050);
    lift.stop();
    pros::delay(2100);
    chassis.arcade(0,0);

    lift.manual(-80);
    pros::delay(300);
    lift.stop();
    claw.open();

    // go forward and turn to claw matchload single pin
    chassis.moveToPoint(1, 14.5, 3000, {.forwards = false, .maxSpeed = 80});
    pros::delay(50);
    lift.lowerUntilStopped();
    chassis.waitUntilDone();
    chassis.turnToHeading(-180, 3000);
    chassis.waitUntilDone();

    // Face the loader and open claw
    chassis.turnToHeading(180, 3000);
    chassis.waitUntilDone();
    claw.open();

    // Go forward and pick up the matchload single pin
    chassis.moveToPose(0, 1, -180, 3000);
    chassis.waitUntilDone();
    claw.close();
    pros::delay(200);
    lift.manual(100);
    pros::delay(150);
    lift.stop();

    // Go backwards and turn to face the goal, also lift the lift a little more
    chassis.moveToPoint(1, 22, 3000, {.forwards = false, .maxSpeed = 80});
    chassis.waitUntilDone();

    chassis.turnToHeading(-25, 2000);
    lift.manual(100);
    pros::delay(300);
    lift.stop();
    chassis.waitUntilDone();

    // Drive into far goal and score single pin
    chassis.arcade(100, 0);
    pros::delay(600);
    chassis.arcade(40, 0);
    pros::delay(100);
    lift.lowerUntilStopped();
    pros::delay(400);
    claw.open();
    pros::delay(300);
    chassis.arcade(0, 0);

    // Back away from the far goal and lower the lift for the loader.
    chassis.moveToPose(1, 24, -34.5, 1500, {.forwards = false, .lead = 0.25, .maxSpeed = 70});
    chassis.waitUntilDone();

    // Align with the wall so the side sensor can correct X before reversing.
    chassis.turnToHeading(0, 1000, {.maxSpeed = 55});
    match_load_ready();
    chassis.waitUntilDone();
    correctXFromWall(baselineWallDistance);
    // Negative X gives the robot more clearance from the right-side wall.
    chassis.moveToPose(-1.5, 0, 0, 5000, {.forwards = false, .lead = 0.25, .maxSpeed = 70});
    chassis.waitUntilDone();
    chassis.arcade(-80, 0);
    pros::delay(100);
    chassis.arcade(0, 0);
    pros::delay(100);

    // Far Goal Matchload Code
    for (int i = 0; i < 4; ++i) {
        // Move to the far goal and score
        start_intake_pick_up();
        const auto detectionStart = pros::millis();
        while (intakePickupStep == 1 &&
               (intakePickupTracking || pros::millis() - detectionStart < 10000U)) {
            update_intake_pick_up(1000U, true);
            if (intakePickupStep == 1) pros::delay(10);
        }
        if (intakePickupStep == 1) {
            cancel_intake_pick_up();
            return;
        }

        chassis.moveToPoint(0, 26, 5000);
        while (intake_pick_up_active()) {
            update_intake_pick_up();
            pros::delay(10);
        }
        chassis.waitUntilDone();
        chassis.turnToHeading(-34.5, 2000);
        chassis.waitUntilDone();

        lift.manual(100);
        pros::delay(350 + 250 * i);
        lift.stop();

        chassis.arcade(80, 0);
        pros::delay(700);
        chassis.arcade(0, 0);
        lift.manual(-80);
        pros::delay(300);
        lift.manual(0);
        claw.open();
        pros::delay(500);

        // Move back to the loader for the next matchload.
        chassis.moveToPose(1, 24, -34.5, 1500, {.forwards = false, .lead = 0.25, .maxSpeed = 70});
        pros::delay(50);
        lift.lowerUntilStopped();
        chassis.waitUntilDone();

        if (i == 3) {
            // Face the loader and pick up the final single pin.
            chassis.turnToHeading(180, 3000);
            chassis.waitUntilDone();
            claw.open();

            chassis.moveToPose(0, 1, -180, 3000);
            chassis.waitUntilDone();
            claw.close();
            pros::delay(200);
            lift.manual(100);
            pros::delay(150);
            lift.stop();
            break;
        }

        // lift.manual(-50);
        // pros::delay(175 * (i + 1));
        // lift.stop();

        match_load_ready();

        // Align with the wall before correcting X.
        chassis.turnToHeading(0, 1000, {.maxSpeed = 55});
        chassis.waitUntilDone();
        correctXFromWall(baselineWallDistance);

        chassis.moveToPose(-1.5, 0, 0, 5000, {.forwards = false, .lead = 0.25, .maxSpeed = 70});
        chassis.waitUntilDone();

        // Seat the robot in the loader for the next pickup.
        chassis.arcade(-80, 0);
        pros::delay(100);
        chassis.arcade(0, 0);
        pros::delay(100);

        // Correct odometry X at the loader for the next lap.
        correctXFromWall(baselineWallDistance);
    }

    // Back out of the loader while facing it, then follow the route to go to toggle
    chassis.moveToPoint(0, 10, 2000, {.forwards = false});
    chassis.waitUntilDone();
    chassis.turnToHeading(-50, 2000);
    chassis.waitUntilDone();
    chassis.moveToPoint(-21.45, 28.00, 5000);
    chassis.waitUntilDone();
    chassis.swingToHeading(0, DriveSide::RIGHT, 2000);
    chassis.waitUntilDone();

    chassis.moveToPoint(-23.25, 67, 3000);
    chassis.waitUntilDone();
    chassis.turnToHeading(-90, 2000);
    chassis.waitUntilDone();

    // toggle
    toggleDriveSequence();

    // Raise the lift during the push into the mid goal.
    chassis.arcade(100, 0);
    lift.manual(100);
    pros::delay(850);
    lift.stop();
    pros::delay(1150);
    chassis.arcade(0, 0);
    claw.open();
}

void start_intake_pick_up() {
    if (intake_pick_up_active()) return;
    claw.open();
    intake.spinInward();
    intakePickupTracking = false;
    intakePickupStep = 1;
}

bool waitForObject() {
    const std::uint32_t startTime = pros::millis();
    std::uint32_t detectedSince = 0;
    bool trackingObject = false;
    for (auto now = startTime; now - startTime < 10000U; now = pros::millis()) {
        const int distance = objectSensor.get();
        if (distance != PROS_ERR && distance > 0 && distance < constants::objectDetectionMaxMm) {
            if (!trackingObject) {
                trackingObject = true;
                detectedSince = now;
            }
            if (now - detectedSince >= 1500U) return true;
        } else {
            trackingObject = false;
        }
        pros::delay(10);
    }
    return false;
}

namespace {
void update_intake_pick_up(std::uint32_t detectionHoldMs, bool latchDetection) {
    const std::uint32_t now = pros::millis();
    if (intakePickupStep == 1) {
        const int distance = objectSensor.get(); // Port 4, millimeters.
        const bool objectDetected =
            distance != PROS_ERR && distance > 0 && distance < constants::objectDetectionMaxMm;
        if (objectDetected || (latchDetection && intakePickupTracking)) {
            if (!intakePickupTracking) {
                intakePickupTracking = true;
                intakePickupStepStartedMs = now;
            }
            if (now - intakePickupStepStartedMs >= detectionHoldMs) {
                intake.stop();
                lift.cancelAuto();
                lift.manual(-100); // Match the lift controller's minimum downward output.
                intakePickupStep = 5;
                intakePickupStepStartedMs = now;
            }
        } else {
            intakePickupTracking = false;
        }
    } else if (intakePickupStep == 5 && now - intakePickupStepStartedMs >= 750U) {
        lift.stop();
        intakePickupStep = 6;
        intakePickupStepStartedMs = now;
    } else if (intakePickupStep == 6 && now - intakePickupStepStartedMs >= 150U) {
        claw.close();
        intakePickupStep = 2;
        intakePickupStepStartedMs = now;
    // Allow the pneumatic claw to finish closing before raising the lift.
    } else if (intakePickupStep == 2 && now - intakePickupStepStartedMs >= 300U) {
        lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
        lift.manual(180);
        intakePickupStep = 3;
        intakePickupStepStartedMs = now;
    } else if (intakePickupStep == 3 && now - intakePickupStepStartedMs >= 200U) {
        wrist.moveUP();
        intakePickupStep = 4;
        intakePickupStepStartedMs = now;
    } else if (intakePickupStep == 4 && now - intakePickupStepStartedMs >= 300U) {
        lift.stop();
        intakePickupStep = 0;
    }
}

}

void update_intake_pick_up() {
    update_intake_pick_up(2001U, false);
}

void intake_pick_up() {
    start_intake_pick_up();
    while (intake_pick_up_active()) {
        update_intake_pick_up();
        pros::delay(10);
    }
}

void match_load_ready() {
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift.manual(100);
    controller.rumble("..");
    pros::delay(550);
    lift.stop();
    wrist.moveDOWN();
    claw.open();
    lift.moveToMatchloadHeight(11.0);
    while (lift.isAuto()) {
        lift.update();
        pros::delay(5);
    }
}
namespace {
constexpr int stackSearchMaxMm = 800;
constexpr int stackGrabDistanceMm = 100;
pros::Distance leftClawDistance(3);
pros::Distance rightClawDistance(5);

void grabStack() {
    claw.close();
    pros::delay(200);
    lift.manual(127);
    pros::delay(300);
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift.stop();
}

void waitForAutoClaw() {
    bool autoClawTriggered = false;
    while (chassis.isInMotion()) {
        int distance = distanceSensor.get(); // PROS 3.8 distance API; millimeters.

        if (distance > 0 && distance <= stackGrabDistanceMm && !autoClawTriggered) {
            autoClawTriggered = true;
            grabStack();
            chassis.cancelMotion();
        }

        pros::delay(5);
    }
}
} // namespace

void toggleDriveSequence() {
    // Backward: 870 ms total, slowing down before reversing.
    chassis.arcade(-127, 0);
    pros::delay(620);
    chassis.arcade(-100, 0);
    pros::delay(50);
    chassis.arcade(-75, 0);
    pros::delay(50);
    chassis.arcade(-50, 0);
    pros::delay(50);
    chassis.arcade(-25, 0);
    pros::delay(50);
    chassis.arcade(0, 0);
    pros::delay(50);

    // Forward: 300 ms total.
    chassis.arcade(100, 0);
    pros::delay(100);
    chassis.arcade(75, 0);
    pros::delay(50);
    chassis.arcade(50, 0);
    pros::delay(50);
    chassis.arcade(25, 0);
    pros::delay(50);
    chassis.arcade(0, 0);
    pros::delay(50);

    // Backward: 500 ms total.
    chassis.arcade(-100, 0);
    pros::delay(300);
    chassis.arcade(-75, 0);
    pros::delay(50);
    chassis.arcade(-50, 0);
    pros::delay(50);
    chassis.arcade(-25, 0);
    pros::delay(50);
    chassis.arcade(0, 0);
    pros::delay(50);

    // // Forward: 300 ms total, slowing to a final stop.
    // chassis.arcade(100, 0);
    // pros::delay(100);
    // chassis.arcade(75, 0);
    // pros::delay(50);
    // chassis.arcade(50, 0);
    // pros::delay(50);
    // chassis.arcade(25, 0);
    // pros::delay(50);
    // chassis.arcade(0, 0);
    // pros::delay(50);
}



void test() {
    chassis.setPose(0, 0, 0);
    chassis.turnToHeading(90, 1000);
    chassis.waitUntilDone();
}

bool turnToStack(StackSearchDirection direction) {
    const int turnPower = direction == StackSearchDirection::Left ? -35 : 35;
    bool found = false;
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);

    while (true) {
        const int center = distanceSensor.get();
        if (center == PROS_ERR) break;

        if (center > 0 && center <= stackSearchMaxMm) {
            found = true;
            break;
        }

        chassis.tank(turnPower, -turnPower, true);
        pros::delay(10);
    }

    leftMotors.brake();
    rightMotors.brake();
    pros::delay(100);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    return found;
}

bool alignByClawDistance() {
    constexpr int noTargetMm = 9999;
    constexpr int maxAlignmentDistanceMm = 100;
    constexpr int turnPower = 25;
    constexpr std::uint32_t timeoutMs = 30000;
    const auto start = pros::millis();
    bool aligned = false;

    while (pros::millis() - start < timeoutMs) {
        const int left = leftClawDistance.get();
        const int center = distanceSensor.get();
        const int right = rightClawDistance.get();
        if (left == PROS_ERR || center == PROS_ERR || right == PROS_ERR) break;

        const int leftMm = left > 0 ? std::min(left, noTargetMm) : noTargetMm;
        const int centerMm = center > 0 ? std::min(center, noTargetMm) : noTargetMm;
        const int rightMm = right > 0 ? std::min(right, noTargetMm) : noTargetMm;
        if (centerMm <= maxAlignmentDistanceMm) {
            aligned = true;
            break;
        }
        if (std::min(leftMm, rightMm) > maxAlignmentDistanceMm || leftMm == rightMm) {
            chassis.tank(0, 0, true);
            pros::delay(10);
            continue;
        }

        const int turn = leftMm < rightMm ? -turnPower : turnPower;
        chassis.tank(turn, -turn, true);
        pros::delay(10);
    }

    chassis.tank(0, 0, true);
    return aligned;
}

bool driveToStack(int leftBackgroundMm, int rightBackgroundMm) {
    constexpr int sideCutoffMm = 500;
    constexpr int sideMatchToleranceMm = 90;
    constexpr int backgroundMarginMm = 90;
    constexpr int maxSteeringPower = 20;
    constexpr int minSteeringPower = 6;
    constexpr int steeringTaperStartMm = 250;
    constexpr int steeringDeadbandMm = 25;
    bool reachedStack = false;

    while (!controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
        const int center = distanceSensor.get();
        const int left = leftClawDistance.get();
        const int right = rightClawDistance.get();
        if (center == PROS_ERR || left == PROS_ERR || right == PROS_ERR) break;

        const bool seesCenter = center > 0 && center <= stackSearchMaxMm;
        const bool seesLeft = left > 0 && left < sideCutoffMm &&
                              leftBackgroundMm != PROS_ERR &&
                              left + backgroundMarginMm <= leftBackgroundMm &&
                              (!seesCenter || std::abs(left - center) <= sideMatchToleranceMm);
        const bool seesRight = right > 0 && right < sideCutoffMm &&
                               rightBackgroundMm != PROS_ERR &&
                               right + backgroundMarginMm <= rightBackgroundMm &&
                               (!seesCenter || std::abs(right - center) <= sideMatchToleranceMm);

        reachedStack = seesCenter && center <= stackGrabDistanceMm;
        if (reachedStack || (!seesCenter && !seesLeft && !seesRight)) break;

        int steeringDirection = 0;
        if (seesLeft && (!seesRight || left + steeringDeadbandMm < right)) {
            steeringDirection = -1;
        } else if (seesRight && (!seesLeft || right + steeringDeadbandMm < left)) {
            steeringDirection = 1;
        }

        int steeringPower = 0;
        if (steeringDirection != 0) {
            const int targetDistance = seesCenter ? center : (steeringDirection < 0 ? left : right);
            const int distanceAboveStop = std::clamp(targetDistance, stackGrabDistanceMm,
                                                     steeringTaperStartMm) - stackGrabDistanceMm;
            steeringPower = minSteeringPower + (maxSteeringPower - minSteeringPower) *
                            distanceAboveStop / (steeringTaperStartMm - stackGrabDistanceMm);
        }
        chassis.arcade(seesCenter ? 28 : 18, steeringDirection * steeringPower, true);
        pros::delay(10);
    }

    chassis.tank(0, 0, true);
    return reachedStack;
}

void testing_ds() {
    const int leftBackgroundMm = leftClawDistance.get();
    const int rightBackgroundMm = rightClawDistance.get();
    if (turnToStack(StackSearchDirection::Right)) {
        driveToStack(leftBackgroundMm, rightBackgroundMm);
    }
}

void auton2() {
    chassis.setPose(0, 0, 0);

    // Move into toggle from the back
    chassis.tank(-55, -10, true);
    pros::delay(400);
    chassis.tank(0, 0, true);
    intake.spinOutward();
    pros::delay(400);
    intake.stop();
    pros::delay(200);
    intake.spinOutward();
    pros::delay(400);
    intake.stop();
    pros::delay(200);
    
    // Go into the goal and score the first pin
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    chassis.arcade(100, -50);
    lift.unfold(wrist, 300);
    // Finish the 1000 ms drive after the 300 ms lift raise.
    pros::delay(700);
    chassis.arcade(0, 0);
    lift.stop();
    chassis.arcade(70, 0);
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    lift.manual(-40);
    pros::delay(500);
    lift.stop();
    claw.open();
    pros::delay(200);
    chassis.arcade(0, 0);
    pros::delay(300);

    // Going into first stack
    chassis.moveToPoint(-5,5, 1000, {.forwards = false});
    chassis.waitUntilDone();
    chassis.turnToHeading(20, 1000);
    chassis.waitUntilDone();
    chassis.moveToPoint(-4.14, 7.35, 1000);
    chassis.waitUntilDone();

    pros::delay(200);
    chassis.arcade(85, 95);
    pros::delay(1000);
    chassis.arcade(0, 0);
    //Non auto Claw Close
    claw.close();
    pros::delay(200);
    lift.manual(127);
    pros::delay(150);
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift.stop();
    // Back up along the diagonal from pickup.
    chassis.moveToPoint(-10.1, 3.6, 1000, {.forwards = false});
    lift.manual(60);
    chassis.waitUntilDone();
    lift.stop();
    chassis.turnToHeading(-8, 1000);
    chassis.waitUntilDone();

    // Start lowering the lift just before the push into the goal ends.
    chassis.arcade(100, 0);
    pros::delay(150);
    lift.manual(-80);
    pros::delay(150);
    lift.stop();
    claw.open();
    chassis.arcade(0, 0);
    pros::delay(100);

    // Back away from the goal while lowering the lift to its bottom stop.
    chassis.moveToPoint(-10, -2, 1000, {.forwards = false});
    lift.lowerUntilStopped();
    chassis.waitUntilDone();

    // Face the next stack and let the distance sensor trigger the claw.
    chassis.turnToPoint(-29.5, 12, 1500);
    chassis.waitUntilDone();
    chassis.moveToPoint(-29.5, 12, 2500);
    waitForAutoClaw();

    // Raise the stack while turning to the goal.
    chassis.turnToHeading(72.5, 3000, {.maxSpeed = 75});
    lift.manual(90);
    pros::delay(400);
    lift.stop();
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    chassis.waitUntilDone();
    // go into the goal
    chassis.arcade(100, 0);
    pros::delay(800);
    chassis.arcade(0, 0);
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    lift.manual(-40);
    pros::delay(200);
    claw.open();
    lift.stop();

    // Back away and prepare to pick up the second stack.
    chassis.moveToPoint(-41, 29, 10000, {.forwards = false, .maxSpeed = 60}, false);
    // Second-stack target extended another 2 inches along the approach from (-41, 29).
    chassis.turnToPoint(-17.108, 49.778, 1500, {
        .maxSpeed = 60, .minSpeed = 20, .earlyExitRange = 3
    });
    lift.lowerUntilStopped();
    chassis.waitUntilDone();
    chassis.moveToPoint(-17.108, 49.778, 10000, {.maxSpeed = 65, .minSpeed = 20});
    waitForAutoClaw();
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    // Raise and score the second stack.
    chassis.turnToHeading(160, 3000, {.maxSpeed = 75});
    lift.manual(100);
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    chassis.waitUntilDone();
    lift.stop();
    chassis.arcade(127, 0);
    pros::delay(625);
    chassis.arcade(40, 0);
    lift.manual(-80);
    pros::delay(250);
    claw.open();
    lift.stop();
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    chassis.arcade(0, 0);

}

// coding first auton, in progress
void auton1() {
    // set position to 0,0
    chassis.setPose(0, 0, 51);

    // Score single pin

    // Unfold while the chassis drives to the goal.

    // Move to goal
    chassis.arcade(100, 0);
    // Raise for clearance, then turn the wrist up while driving.
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift.unfold(wrist);
    pros::delay(200);
    // Stop lift and chassis
    lift.stop();
    chassis.arcade(40, 0);
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    // Move lift down once at goal
    lift.manual(-100);
    pros::delay(300);
    lift.manual(0);
    pros::delay(200);
    // Open claw to score
    claw.open();
    pros::delay(200);
    
    // Two extra inches behind the original (5.5, 3) target along the 51-degree heading.
    chassis.moveToPoint(3.946, 1.741, 10000, {.forwards = false, .maxSpeed = 50}, false);
    
    // First-stack target shifted 0.125 inch left relative to the approach.
    chassis.turnToPoint(-2.261, 7.791, 1500, {.maxSpeed = 50});
    chassis.waitUntilDone();


    // Drive to the same target while checking the distance sensor.
    chassis.moveToPoint(-2.261, 7.791, 10000, {
        .maxSpeed = 75
    });
    waitForAutoClaw();
    
    
    // Close only once per move; continue to the next auton step when motion ends.
    
    pros::delay(200);
    
    // turn to the goal
    chassis.turnToHeading(85, 3000, {.maxSpeed = 75});
    lift.manual(90);
    pros::delay(600);
    lift.stop();
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    chassis.waitUntilDone();
    lift.stop();
    // go into the goal
    chassis.arcade(100, 0);
    pros::delay(800);
    chassis.arcade(0, 0);
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    lift.manual(-100);
    pros::delay(200);
    claw.open();
    lift.stop();
    // return;
    // move backwards
    chassis.moveToPoint(-1, 7, 10000, {.forwards = false, .maxSpeed = 75}, false);
    
    // Face the stack from the current pose before driving directly toward it.
    chassis.turnToPoint(13.6, 28.7, 3000, {.maxSpeed = 75}, false);
    // Approach the stack at 40 degrees; a smaller lead reduces the approach curve.
    chassis.moveToPose(13.6, 28.7, 34, 10000, {.lead = 0.25, .maxSpeed = 75});
    waitForAutoClaw();

    // Turn to face the goal
    chassis.turnToHeading(173.82, 3000, {.maxSpeed = 75});
    lift.manual(80);
    pros::delay(800);
    lift.stop();
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    chassis.waitUntilDone();
    // Move to goal
    chassis.arcade(100, 0);
    pros::delay(800);
    chassis.arcade(30, 0);
    // drop the pin and cup
    lift.manual(-100);
    pros::delay(200);
    claw.open();
    lift.stop();
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);

    // Small forward nudge before the chained toggle approach.
    chassis.arcade(-70, 0);
    pros::delay(100);

    // Lock the left side and hand off without waiting to settle.
    chassis.swingToHeading(290, lemlib::DriveSide::LEFT, 3000, {
        .direction = lemlib::AngularDirection::CW_CLOCKWISE,
        .maxSpeed = 127, .minSpeed = 70, .earlyExitRange = 8
    }, false);
    chassis.arcade(-127, 0);
    pros::delay(300);
    chassis.swingToHeading(320, lemlib::DriveSide::LEFT, 3000, {
        .direction = lemlib::AngularDirection::CW_CLOCKWISE,
        .maxSpeed = 127, .minSpeed = 127, .earlyExitRange = 8
    }, false);
    toggleDriveSequence();

    return;
    // Assume scoring is 5 inches forward from (13.6, 28.7) at 173.82 degrees.
    // Back up 10 inches from that estimated scoring position.
    // lift.manual(-100);
    // chassis.moveToPoint(13.062, 33.671, 10000, {
    //     .forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2
    // });
    // pros::delay(250);
    // lift.stop();
    
    // // Chain the turn into the forward move without waiting to settle.
    // chassis.turnToHeading(110, 3000, {
    //     .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 8
    // });
    
    
    // // Finish and settle at the point before starting the final turn.
    // chassis.moveToPoint(41, 23, 10000, {.maxSpeed = 127}, false);
    // chassis.turnToHeading(0, 3000, {.maxSpeed = 127}, false);
    // // Drive 35 inches forward at 150 degrees.
    // chassis.moveToPoint(30.562, 3.360, 10000, {.maxSpeed = 127}, false);

    // return;
}

