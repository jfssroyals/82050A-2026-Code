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

extern pros::Imu imu;
extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;

//----------------
// ---- WALL AND STACK HELPERS ----
//----------------
namespace {
constexpr int wallDistanceToXSign = -1;

constexpr int stackSearchMaxMm = 800;

bool isValidSideDistance(int distanceMm) {
    return distanceMm != PROS_ERR && distanceMm > 0 && distanceMm < 9999;
}

int readStableWallDistanceMm() {
    int samples[5];
    for (int i = 0; i < 5; ++i) {
        if (i > 0) pros::delay(25);
        samples[i] = rightSideDistanceSensor.get();
        if (!isValidSideDistance(samples[i])) return PROS_ERR;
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

bool headingInRange(double heading, double referenceHeading, double tolerance) {
    return std::abs(std::remainder(heading - referenceHeading, 360.0)) <= tolerance;
}

bool findStackByTurning(StackSearchDirection direction, int& centerMm, double& targetHeading,
                        double referenceHeading = 0, double headingTolerance = 180) {
    constexpr std::uint32_t searchTimeoutMs = 4000;
    const bool limitedHeading = headingTolerance < 180;
    const int searchSpeed = limitedHeading ? 20 : 30;
    int turnPower = direction == StackSearchDirection::Left ? -searchSpeed : searchSpeed;
    bool reversed = false;
    const auto start = pros::millis();
    bool found = false;
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);

    while (pros::millis() - start < searchTimeoutMs &&
           !controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
        const int center = distanceSensor.get();
        if (center == PROS_ERR) break;

        const double heading = limitedHeading ? chassis.getPose().theta : 0;
        const bool inRange = !limitedHeading ||
            headingInRange(heading, referenceHeading, headingTolerance);
        if (center > 0 && center <= stackSearchMaxMm && inRange) {
            targetHeading = limitedHeading ? heading : imu.get_heading();
            centerMm = center;
            found = true;
            break;
        }

        if (limitedHeading) {
            const double offset = std::remainder(heading - referenceHeading, 360.0);
            if (!std::isfinite(offset)) break;
            if ((turnPower > 0 && offset >= headingTolerance) ||
                (turnPower < 0 && offset <= -headingTolerance)) {
                if (reversed) break;
                turnPower = -turnPower;
                reversed = true;
            }
        }

        chassis.tank(turnPower, -turnPower, true);
        pros::delay(10);
    }

    leftMotors.brake();
    rightMotors.brake();
    pros::delay(100);
    if (found && limitedHeading) {
        found = headingInRange(chassis.getPose().theta, referenceHeading, headingTolerance);
    }
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    return found;
}

void grabStack() {
    claw.close();
    pros::delay(200);
    lift.manual(127);
    pros::delay(300);
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift.stop();
}

bool adjustement() {
    constexpr int sideClearanceMm = 250;
    constexpr int closeDistanceMm = 50;
    constexpr int turnPower = 22;
    constexpr int forwardPower = 32;
    constexpr std::uint32_t brakeSettleMs = 60;
    constexpr std::uint32_t timeoutMs = 4000;

    const auto start = pros::millis();
    const auto canContinue = [&] {
        return pros::millis() - start < timeoutMs &&
               !controller.get_digital(pros::E_CONTROLLER_DIGITAL_X);
    };
    const auto brakeAndSettle = [&] {
        const auto leftMode = leftMotors.get_brake_mode();
        const auto rightMode = rightMotors.get_brake_mode();
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
        leftMotors.brake();
        rightMotors.brake();
        pros::delay(brakeSettleMs);
        leftMotors.set_brake_mode_all(leftMode);
        rightMotors.set_brake_mode_all(rightMode);
    };

    const auto clearSide = [&](pros::Distance& sensor, int turn) {
        while (canContinue()) {
            const int sideMm = sensor.get();
            if (sideMm == PROS_ERR || sideMm <= 0) break;
            if (sideMm > sideClearanceMm) {
                brakeAndSettle();
                return true;
            }
            chassis.arcade(0, turn, true);
            pros::delay(10);
        }
        brakeAndSettle();
        return false;
    };

    if (!clearSide(rightClawDistance, turnPower)) return false;
    if (!clearSide(leftClawDistance, -turnPower)) return false;

    while (canContinue()) {
        const int centerMm = distanceSensor.get();
        if (centerMm == PROS_ERR || centerMm <= 0) break;
        if (centerMm < closeDistanceMm) {
            brakeAndSettle();
            if (!canContinue()) return false;
            grabStack();
            return true;
        }
        chassis.arcade(forwardPower, 0, true);
        pros::delay(10);
    }

    brakeAndSettle();
    return false;
}

bool pickUpStackAfterTurn(lemlib::MoveToPointParams approachParams = {}) {
    if (!turnToStack(StackSearchDirection::Left)) return false;

    constexpr int stackStandoffMm = 150;
    const auto stackPose = chassis.getPose();
    const int stackDistanceMm = distanceSensor.get();
    if (stackDistanceMm <= 0 || stackDistanceMm > stackSearchMaxMm) return false;

    if (stackDistanceMm > stackStandoffMm) {
        const float travelInches = (stackDistanceMm - stackStandoffMm) / 25.4f;
        const float headingRadians = lemlib::degToRad(stackPose.theta);
        chassis.moveToPoint(stackPose.x + travelInches * std::sin(headingRadians),
                            stackPose.y + travelInches * std::cos(headingRadians),
                            2500, approachParams, false);
    }

    return adjustement();
}
}

namespace {
int intakePickupStep = 0; // 0 idle, 1 detecting, 2 gripping, 3 raising, 4 flipping, 5 lowering, 6 settling.
bool intakePickupTracking = false;
std::uint32_t intakePickupStepStartedMs = 0;
int intakePickupStage = 2;
constexpr std::uint32_t stageRaiseMs[] = {
    175, 400, 650, 950
};
void update_intake_pick_up(std::uint32_t detectionHoldMs, bool latchDetection);
void liftToStage(int stage);

void driveIntoSinglePinLoader(std::uint32_t driveTimeMs, int pickupThrottle, bool trackLeftWall, bool openClaw = true) {
    // Face the loader and open claw
    chassis.turnToHeading(180, 3000);
    chassis.waitUntilDone();
    if (openClaw) claw.open();

    // Hold the loader heading, with wall correction enabled for the earlier pickup.
    constexpr int pickupWallGapMm = 100;
    const std::uint32_t pickupStart = pros::millis();
    while (pros::millis() - pickupStart < driveTimeMs) {
        float targetHeading = 180.0f;
        const int leftMm = trackLeftWall ? leftSideDistanceSensor.get() : PROS_ERR;
        if (isValidSideDistance(leftMm)) {
            const int gapErrorMm = leftMm - pickupWallGapMm;
            if (std::abs(gapErrorMm) > 5) {
                targetHeading += std::clamp(-0.35f * gapErrorMm, -12.0f, 12.0f);
            }
        }

        const float heading = chassis.getPose().theta;
        int turn = 0;
        if (std::isfinite(heading)) {
            const float headingError = std::remainder(targetHeading - heading, 360.0f);
            turn = static_cast<int>(std::round(std::clamp(2.0f * headingError, -25.0f, 25.0f)));
        }
        chassis.arcade(pickupThrottle, turn, true);
        pros::delay(20);
    }
    chassis.arcade(0, 0);
}

void pickUpMatchloadSinglePin(std::uint32_t driveTimeMs = 1000U, int pickupThrottle = 76, bool trackLeftWall = true) {
    driveIntoSinglePinLoader(driveTimeMs, pickupThrottle, trackLeftWall);
    claw.close();
    pros::delay(200);
    lift.manual(100);
    pros::delay(150);
    lift.stop();
}

}

bool intake_pick_up_active() { return intakePickupStep != 0; }

void cancel_intake_pick_up() {
    if (!intake_pick_up_active()) return;
    intake.stop();
    lift.stop();
    intakePickupStep = 0;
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
                lift.manual(-100);
                intakePickupStep = 5;
                intakePickupStepStartedMs = now;
            }
        } else {
            intakePickupTracking = false;
        }

    } else if (intakePickupStep == 5 && now - intakePickupStepStartedMs >= 600U) {
        lift.stop();
        intakePickupStep = 6;
        intakePickupStepStartedMs = now;

    } else if (intakePickupStep == 6 && now - intakePickupStepStartedMs >= 20U) {
        claw.close();
        intakePickupStep = 2;
        intakePickupStepStartedMs = now;
    // Allow the pneumatic claw to finish closing before raising the lift.

    } else if (intakePickupStep == 2 && now - intakePickupStepStartedMs >= 120U) {
        lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
        lift.manual(100);
        intakePickupStep = 3;
        intakePickupStepStartedMs = now;

    } else if (intakePickupStep == 3) {
        const auto elapsed = now - intakePickupStepStartedMs;
        const auto raiseTime = stageRaiseMs[intakePickupStage - 1];
        
        if (elapsed >= raiseTime){
            lift.stop();
            wrist.moveUP();

            intakePickupStep = 4;
            intakePickupStepStartedMs = now;
        }

    } else if (intakePickupStep == 4 && now - intakePickupStepStartedMs >= 250U) {
        intakePickupStep = 0;
    }
}

}

void update_intake_pick_up() {
    update_intake_pick_up(688U, false);
}

void match_load_ready() {
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift.manual(100);
    controller.rumble("..");
    pros::delay(500);
    lift.stop();
    wrist.moveDOWN();
    claw.open();
}
void toggleDriveSequence() {
    chassis.moveToPoint(0, -7, 1000);
    chassis.waitUntilDone();
    chassis.turnToHeading(-50, 1000);
    chassis.waitUntilDone();
    chassis.moveToPoint(37, -44, 1000, {.forwards = false});
    chassis.waitUntilDone();
    chassis.turnToHeading(0, 1000);
    chassis.waitUntilDone();
    chassis.moveToPose(-1, -67, 90, 2000, {.forwards = false, .lead = 0.5});
    chassis.waitUntilDone();
    // Backward: 920 ms total, slowing down before reversing.
    // chassis.arcade(-127, 0);
    // pros::delay(670);
    // chassis.arcade(-100, 0);
    // pros::delay(50);
    // chassis.arcade(-75, 0);
    // pros::delay(50);
    // chassis.arcade(-50, 0);
    // pros::delay(50);
    // chassis.arcade(-25, 0);
    // pros::delay(50);
    // chassis.arcade(0, 0);
    // pros::delay(50);

    // // Forward: 300 ms total.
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

    // // Backward: 500 ms total.
    // chassis.arcade(-100, 0);
    // pros::delay(300);
    // chassis.arcade(-75, 0);
    // pros::delay(50);
    // chassis.arcade(-50, 0);
    // pros::delay(50);
    // chassis.arcade(-25, 0);
    // pros::delay(50);
    // chassis.arcade(0, 0);
    // pros::delay(50);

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

//---------------------------------------------------------------------------------//
//                             MATCH AUTON                                        //
//-------------------------------------------------------------------------------//

bool turnToStack(StackSearchDirection direction) {
    int centerMm = 0;
    double targetHeading = 0;
    return findStackByTurning(direction, centerMm, targetHeading);
}

bool turnToStack(StackSearchDirection direction, double heading, double headingTolerance) {
    if (!std::isfinite(heading) || !(headingTolerance > 0 && headingTolerance <= 180)) {
        return false;
    }
    int centerMm = 0;
    double targetHeading = 0;
    return findStackByTurning(direction, centerMm, targetHeading, heading, headingTolerance);
}

void threeStack() {
    chassis.setPose(0, 0, 0);

    // chassis.tank(-55, -10, true);
    // pros::delay(400);
    // chassis.tank(0, 0, true);
    // Toggle
    auto_Side_Toggle(AllianceColor::Blue);
    
    // Go into the goal and score the first pin
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    chassis.arcade(127, -114); //100, -80
    pros::delay(100);
    lift.unfold(wrist, 300);
    // Finish the 1000 ms drive after the 300 ms lift raise.
    pros::delay(600); //800
    chassis.arcade(0, 0);
    lift.stop();
    chassis.arcade(127, 0);//127,0
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    lift.manual(-40);//-40
    pros::delay(500);
    lift.stop();
    pros::delay(100);
    claw.open();
    pros::delay(200);
    chassis.arcade(0, 0);
    pros::delay(300);
    
    // Going into first stack
    chassis.moveToPoint(-6.6, 17.0, 1000, {.forwards = false, .minSpeed = 30, .earlyExitRange = 0.5}, false);
    chassis.turnToHeading(20, 1000, {.minSpeed = 25, .earlyExitRange = 3}, false);

    // Forward before curving.
    chassis.moveToPoint(-6, 19, 1000, {.minSpeed = 30, .earlyExitRange = 0.5}, false);
    // return;
    chassis.arcade(95, 102);
    pros::delay(800);
    chassis.arcade(0, 0);
    // return;
    //Non auto Claw Close
    claw.close();
    pros::delay(100);
    lift.manual(127);
    pros::delay(150);
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift.stop();
    // Back up along the diagonal from pickup.
    chassis.moveToPoint(-8.35, 14.6, 1000,
                        {.forwards = false, .minSpeed = 60, .earlyExitRange = 0.75});
    lift.manual(90);
    chassis.waitUntilDone();

    lift.stop();
    chassis.turnToHeading(-2, 1000, {.minSpeed = 45, .earlyExitRange = 3}, false);
    
    // lower lift once at base
    chassis.arcade(127, 0);
    pros::delay(600);
    chassis.arcade(0, 0);
    pros::delay(50);
    lift.manual(-80);
    pros::delay(300);
    lift.manual(0);
    claw.open();
    pros::delay(200);
    // return;
    // Back away from the goal while lowering the lift to its bottom stop.

    chassis.moveToPose(-10, 6, 0, 2000, {.forwards = false, .minSpeed = 75, .earlyExitRange = 1});
    
    // Queue the turn so lowering the lift cannot delay its start.
    chassis.turnToHeading(-38, 1500, {.minSpeed = 40, .earlyExitRange = 3});
    lift.lowerUntilStopped();
    chassis.waitUntilDone();
    if (!pickUpStackAfterTurn({.minSpeed = 80, .earlyExitRange = 0.5})) return;
    
    // Raise the stack while turning to the goal.
    lift.manual(80);
    chassis.turnToHeading(40, 3000, {.minSpeed = 100});
    chassis.waitUntilDone();
    // go into the goal and score
    chassis.arcade(100, 0);
    pros::delay(700);
    lift.stop();
    chassis.arcade(0, 0);
    lift.manual(-90);
    pros::delay(350);
    lift.manual(0);
    claw.open();
    pros::delay(200);
    
    // Back away and prepare to pick up the second stack.
    chassis.moveToPoint(-25.5, 27.6, 10000,
                        {.forwards = false, .minSpeed = 75, .earlyExitRange = 1});
    lift.lowerUntilStopped(2000, 127);
    
    // Roughly face the second stack, then search with the middle distance sensor.
    chassis.turnToHeading(37, 1500, {.minSpeed = 100, .earlyExitRange = 3});
    chassis.waitUntilDone();
    
    if (!pickUpStackAfterTurn({.minSpeed = 100, .earlyExitRange = 0.5})) return;

    
    // Raise and score the second stack.
    // Raise and score the second stack.
    lift.manual(127);
    chassis.turnToHeading(155, 3000, {.minSpeed = 80, .earlyExitRange = 5}, false);
    chassis.arcade(127, 0);
    pros::delay(300);
    lift.stop();
    pros::delay(550);
    chassis.arcade(50, 0);
    lift.manual(-80);
    pros::delay(300);
    lift.manual(0);
    claw.open();
    pros::delay(500);
    
    // Auton skills part
    chassis.arcade(-100, 0);
    pros::delay(300);
    chassis.arcade(0, 0);
    chassis.turnToHeading(180, 1500);
    lift.lowerUntilStopped();
    chassis.waitUntilDone();
    chassis.moveToPoint(-13, 70, 10000, {.forwards = false, .maxSpeed = 80});
    chassis.waitUntilDone();
    match_load_ready();
    constexpr float loaderHeading = -90;
    constexpr int loaderSideTargetMm = 130;
    chassis.turnToHeading(loaderHeading, 3000);
    chassis.waitUntilDone();

    const std::uint32_t loaderApproachStart = pros::millis();
    while (pros::millis() - loaderApproachStart < 1500U) {
        const int rightMm = rightSideDistanceSensor.get();
        const bool useRightSensor = isValidSideDistance(rightMm);
        const int sideMm = useRightSensor ? rightMm : leftSideDistanceSensor.get();
        const float heading = chassis.getPose().theta;
        float headingOffset = 0.0f;
        if (isValidSideDistance(sideMm)) {
            const int gapErrorMm = sideMm - loaderSideTargetMm;
            // Reverse steering toward a wall changes sign when the wall is on the other side.
            const float steeringGain = useRightSensor ? -0.35f : 0.35f;
            if (std::abs(gapErrorMm) > 5) {
                headingOffset = std::clamp(steeringGain * gapErrorMm, -12.0f, 12.0f);
            }
        }

        int turn = 0;
        if (std::isfinite(heading)) {
            const float headingError = std::remainder(loaderHeading + headingOffset - heading, 360.0f);
            turn = static_cast<int>(std::round(std::clamp(2.0f * headingError, -25.0f, 25.0f)));
        }
        chassis.arcade(-80, turn);
        pros::delay(20);
    }
    chassis.arcade(0, 0);
}

// coding first auton, in progress
void twoStackAWP() {
    chassis.setPose(0, 0, 0);

    // chassis.tank(-55, -10, true);
    // pros::delay(400);
    // chassis.tank(0, 0, true);
    // Toggle
    auto_Side_Toggle(AllianceColor::Blue);
    
    // Go into the goal and score the first pin
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    chassis.arcade(127, -114); //100, -80
    pros::delay(100);
    lift.unfold(wrist, 300);
    // Finish the 1000 ms drive after the 300 ms lift raise.
    pros::delay(600); //800
    chassis.arcade(0, 0);
    lift.stop();
    chassis.arcade(127, 0);//127,0
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    lift.manual(-40);//-40
    pros::delay(500);
    lift.stop();
    pros::delay(100);
    claw.open();
    pros::delay(200);
    chassis.arcade(0, 0);
    pros::delay(300);
    
    // Going into first stack
    chassis.moveToPoint(-6.6, 17.0, 1000, {.forwards = false, .minSpeed = 30, .earlyExitRange = 0.5}, false);
    chassis.turnToHeading(20, 1000, {.minSpeed = 25, .earlyExitRange = 3}, false);

    // Forward before curving.
    chassis.moveToPoint(-6, 19, 1000, {.minSpeed = 30, .earlyExitRange = 0.5}, false);
    // return;
    chassis.arcade(95, 102);
    pros::delay(800);
    chassis.arcade(0, 0);
    // return;
    //Non auto Claw Close
    claw.close();
    pros::delay(100);
    lift.manual(127);
    pros::delay(150);
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift.stop();
    // Back up along the diagonal from pickup.
    chassis.moveToPoint(-8.35, 14.6, 1000,
                        {.forwards = false, .minSpeed = 60, .earlyExitRange = 0.75});
    lift.manual(90);
    chassis.waitUntilDone();

    lift.stop();
    chassis.turnToHeading(-2, 1000, {.minSpeed = 45, .earlyExitRange = 3}, false);
    
    // lower lift once at base
    chassis.arcade(127, 0);
    pros::delay(600);
    chassis.arcade(0, 0);
    pros::delay(50);
    lift.manual(-80);
    pros::delay(300);
    lift.manual(0);
    claw.open();
    pros::delay(200);
    // return;
    // Back away from the goal while lowering the lift to its bottom stop.

    chassis.moveToPose(-10, 6, 0, 2000, {.forwards = false, .minSpeed = 75, .earlyExitRange = 1});
    
    // Queue the turn so lowering the lift cannot delay its start.
    chassis.turnToHeading(-38, 1500, {.minSpeed = 40, .earlyExitRange = 3});
    lift.lowerUntilStopped();
    chassis.waitUntilDone();
    if (!pickUpStackAfterTurn({.minSpeed = 80, .earlyExitRange = 0.5})) return;


    // code to score this standing stack onto neutral
    // turn to heading 135 to face neutral goal
    chassis.turnToHeading(160, 3000);
    chassis.waitUntilDone();
    
    // go forward into neutral goal while raising lift to score
    lift.manual(70);
    chassis.arcade(100, 0);
    pros::delay(1000);
    chassis.arcade(0, 0);
    lift.stop();
    
    
    // score
    lift.manual(-80);
    pros::delay(350);
    lift.manual(0);
    claw.open();
    pros::delay(200);
}

void twoStack() {
    chassis.setPose(0, 0, 0);

    // chassis.tank(-55, -10, true);
    // pros::delay(400);
    // chassis.tank(0, 0, true);
    // Toggle
    auto_Side_Toggle(AllianceColor::Blue);
    
    // Go into the goal and score the first pin
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    chassis.arcade(127, -114); //100, -80
    pros::delay(100);
    lift.unfold(wrist, 300);
    // Finish the 1000 ms drive after the 300 ms lift raise.
    pros::delay(600); //800
    chassis.arcade(0, 0);
    lift.stop();
    chassis.arcade(127, 0);//127,0
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    lift.manual(-40);//-40
    pros::delay(500);
    lift.stop();
    pros::delay(100);
    claw.open();
    pros::delay(200);
    chassis.arcade(0, 0);
    pros::delay(300);
    
    // No side stack going straight to move to point 
    chassis.moveToPose(-7, 6, 0, 2000, {.forwards = false, .minSpeed = 75, .earlyExitRange = 1});
    
    // Queue the turn so lowering the lift cannot delay its start.
    chassis.turnToHeading(-38, 1500, {.minSpeed = 40, .earlyExitRange = 3});
    lift.lowerUntilStopped();
    chassis.waitUntilDone();
    if (!pickUpStackAfterTurn({.minSpeed = 80, .earlyExitRange = 0.5})) return;
    
    // Raise the stack while turning to the goal.
    lift.manual(60);
    chassis.turnToHeading(40, 3000, {.minSpeed = 100});
    chassis.waitUntilDone();
    // go into the goal and score
    chassis.arcade(100, 0);
    pros::delay(700);
    lift.stop();
    chassis.arcade(0, 0);
    lift.manual(-90);
    pros::delay(350);
    lift.manual(0);
    claw.open();
    pros::delay(200);
    
    // Back away and prepare to pick up the second stack.
    chassis.moveToPoint(-25.5, 27.6, 10000,
                        {.forwards = false, .minSpeed = 75, .earlyExitRange = 1});
    lift.lowerUntilStopped(2000, 127);
    
    // Roughly face the second stack, then search with the middle distance sensor.
    chassis.turnToHeading(37, 1500, {.minSpeed = 100, .earlyExitRange = 3});
    chassis.waitUntilDone();
    
    if (!pickUpStackAfterTurn({.minSpeed = 100, .earlyExitRange = 0.5})) return;

    
    // Raise and score the second stack.
    // Raise and score the second stack.
    lift.manual(90);
    chassis.turnToHeading(155, 3000, {.minSpeed = 80, .earlyExitRange = 5}, false);
    chassis.arcade(127, 0);
    pros::delay(300);
    lift.stop();
    pros::delay(550);
    chassis.arcade(50, 0);
    lift.manual(-80);
    pros::delay(300);
    lift.manual(0);
    claw.open();
    pros::delay(500);
}

//---------------------------------------------------------------------------------//
//                             AUTON SKILLS                                       //
//-------------------------------------------------------------------------------//

void fast_near_goal(){
    chassis.setPose(0,0,0);
    // start_intake_pick_up(4);
    // while (intakePickupStep == 1) {
    //     update_intake_pick_up();
    //     pros::delay(10);
    // }

    // pros::Task pickup(pickupTask);

    chassis.moveToPoint(0, 8.8, 1000, {.minSpeed = 80, .earlyExitRange = 1.5});

    chassis.waitUntilDone();

    chassis.swingToHeading(-90, DriveSide::LEFT, 1000, {.minSpeed = 70, .earlyExitRange = 4});
    chassis.waitUntilDone();
    auto swingPose = chassis.getPose();

    chassis.moveToPoint(-25, chassis.getPose().y, 1000);
    // pickup.join();
    chassis.waitUntilDone();
    chassis.arcade(100, 0);
    pros::delay(300);
    chassis.arcade(0, 0);
    // pros::Task liftDownTask(lowerLiftForNearGoal);

    chassis.waitUntilDone();
    chassis.moveToPoint(-0.5, chassis.getPose().y, 1000, {.forwards = false});
    chassis.waitUntilDone();
    // liftDownTask.join();
}

void fast_far_goal(){
    // start_intake_pick_up(3);
    // while (intakePickupStep == 1) {
    //     update_intake_pick_up();
    //     pros::delay(10);
    // }
    // pros::Task pickup(pickupTask);

    chassis.setPose(0, 0, 0);

    // trial - can remove later
    // followRightWall({.inches = 10, .gapMm = 108, .reverse = true});

    // runs the far goal auton after scoring the single pin
    chassis.moveToPoint(0, 22.5, 1000, {.minSpeed = 60, .earlyExitRange = 1.5}); // minspeed 80 before
    chassis.waitUntilDone();
    chassis.turnToHeading(-42.18, 1000, {.minSpeed = 70, .earlyExitRange = 1.5});
    chassis.waitUntilDone();
    // pickup.join();
    chassis.arcade(100, 0);
    pros::delay(450); //300
    chassis.arcade(0, 0);
    pros::delay(600);
    // chassis.arcade(-100, 0);
    // pros::delay(100);
    // chassis.arcade(0,0);

    chassis.moveToPoint(1.5, 27.5, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 0.5}); //inconsistent should switch to arcade instead, since the point can get messed up overtime
    chassis.waitUntilDone();
    chassis.turnToHeading(0, 1000);
    chassis.waitUntilDone();
    followRightWall({.inches = 25, .gapMm = 108, .reverse = true});

    // ------------ OLD -----------------------
    // chassis.moveToPose(0.5, 2.5, 0, 2000, {.forwards = false, .lead = 0.2});
    // chassis.waitUntilDone();
    // chassis.arcade(-100, 0);
    // pros::delay(400);
    // chassis.arcade(0, 0);
    // ---------------------------------------
    // chassis.moveToPoint(0.5, 29, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 0.5}); //29
    // chassis.waitUntilDone();
    // chassis.turnToHeading(0, 1000);
    return;
    chassis.waitUntilDone();
    chassis.arcade(-100, 0);
    pros::delay(925);
    chassis.arcade(0, 0);
}

// add a 10 deg tolerance to the heading error, so that the robot can still follow the wall even if it is slightly misaligned with the wall.
// 

bool followRightWall(WallFollow options) {
    const int direction = options.reverse ? -1 : 1;
    const auto start = chassis.getPose();
    // LemLib measures clockwise from +Y. Ignore sideways drift when counting inches.
    const float radians = lemlib::degToRad(start.theta);
    const float forwardX = std::sin(radians);
    const float forwardY = std::cos(radians);
    while (true) {
        const auto pose = chassis.getPose();
        const float alongWall = (pose.x - start.x) * forwardX + (pose.y - start.y) * forwardY;
        const float remaining = options.inches - direction * alongWall;
        const int gap = rightSideDistanceSensor.get();
        const float headingError = std::remainder(start.theta - pose.theta, 360.0f);
        if (!isValidSideDistance(gap) || std::abs(gap - options.gapMm) > 150 ||
            !std::isfinite(headingError) || !std::isfinite(remaining) || options.inches <= 0) {
            chassis.arcade(0, 0, true);
            return false;
        }
        if (remaining <= 0) break;

        // Too far from the wall? Turn right going forward, left in reverse.
        const float error = gap - options.gapMm;
        const float wallTurn = std::abs(error) <= constants::wallToleranceMm ? 0.0f :
            direction * constants::wallFollow_kP * error;
        // Straighten even inside the gap tolerance. Only wallTurn changes sign in reverse.
        const float headingTurn = constants::wallHeading_kP * headingError;
        const int turn = std::lround(std::clamp(wallTurn + headingTurn, -25.0f, 25.0f));
        // Ease off the throttle over the final six inches.
        const int speed = std::lround(std::clamp(remaining * 10, 18.0f, 60.0f));
        chassis.arcade(direction * speed, turn, true);
        pros::delay(20);
    }
    chassis.arcade(0, 0, true);
    return true;
}

bool followLeftWall(WallFollow options) {
    const int direction = options.reverse ? -1 : 1;
    const auto start = chassis.getPose();
    // LemLib measures clockwise from +Y. Ignore sideways drift when counting inches.
    const float radians = lemlib::degToRad(start.theta);
    const float forwardX = std::sin(radians);
    const float forwardY = std::cos(radians);
    while (true) {
        const auto pose = chassis.getPose();
        const float alongWall = (pose.x - start.x) * forwardX + (pose.y - start.y) * forwardY;
        const float remaining = options.inches - direction * alongWall;
        const int gap = leftSideDistanceSensor.get();
        const float headingError = std::remainder(start.theta - pose.theta, 360.0f);
        if (!isValidSideDistance(gap) || std::abs(gap - options.gapMm) > 150 ||
            !std::isfinite(headingError) || !std::isfinite(remaining) || options.inches <= 0) {
            chassis.arcade(0, 0, true);
            return false;
        }
        if (remaining <= 0) break;

        // Too far from the wall? Turn left going forward, right in reverse.
        const float error = gap - options.gapMm;
        const float wallTurn = std::abs(error) <= constants::wallToleranceMm ? 0.0f :
            -direction * constants::wallFollow_kP * error;
        // Straighten even inside the gap tolerance. Only wallTurn changes sign in reverse.
        const float headingTurn = constants::wallHeading_kP * headingError;
        const int turn = std::lround(std::clamp(wallTurn + headingTurn, -25.0f, 25.0f));
        // Ease off the throttle over the final six inches.
        const int speed = std::lround(std::clamp(remaining * 10, 18.0f, 60.0f));
        chassis.arcade(direction * speed, turn, true);
        pros::delay(20);
    }
    chassis.arcade(0, 0, true);
    return true;
}

bool TestWallFollow(float targetGapMm, float travelInches, pros::Distance& sensor) {
    // Positive steering turns right. Mirror the correction for a left wall.
    const bool left = &sensor == &leftSideDistanceSensor;
    const int side = left ? -1 : 1;
    const auto start = chassis.getPose();
    bool success = false;

    if ((!left && &sensor != &rightSideDistanceSensor) ||
        !std::isfinite(targetGapMm) || targetGapMm <= 0 ||
        !std::isfinite(travelInches) || travelInches <= 0) {
        chassis.arcade(0, 0, true);
        return false;
    }

    float averageGap = 0;
    float lastSampleInches = 0;
    while (true) {
        const int gap = sensor.get();
        if (!isValidSideDistance(gap) || std::abs(gap - targetGapMm) > 150) break;
        if (averageGap == 0) averageGap = gap;

        const auto pose = chassis.getPose();
        const float traveled = std::hypot(pose.x - start.x, pose.y - start.y);
        if (!std::isfinite(traveled)) break;
        const float remaining = travelInches - traveled;
        const float error = gap - targetGapMm;
        if (remaining <= 0) {
            success = std::abs(error) <= 5;
            break;
        }

        // A growing gap means we're angled away, even if we're near the target.
        // A shrinking gap tells us to start straightening before we overshoot.
        const float gapChange = gap - averageGap;
        // Update the average every quarter inch so repeated readings don't erase the trend.
        if (std::abs(traveled - lastSampleInches) >= 0.25f) {
            averageGap += 0.25f * gapChange;
            lastSampleInches = traveled;
        }
        const float correction = 0.48f * error + 1.5f * gapChange;
        const int turn = std::lround(std::clamp(side * correction, -25.0f, 25.0f));
        const int speed = std::lround(std::clamp(remaining * 10, 18.0f, 45.0f));
        chassis.arcade(speed, turn, true);
    }
    chassis.arcade(0, 0, true);
    return success;
}

void autonskills2() {
    fast_near_goal();
    
    // Single Pin
    chassis.turnToHeading(180, 4000);
    chassis.waitUntilDone();

    // Wall follow to pickup single pin
    TestWallFollow(130, 9, leftSideDistanceSensor);

    return;

    chassis.arcade(100, 0);
    pros::delay(450);
    chassis.arcade(0, 0);
    pros::delay(350);


    // Go backwards and turn to face the goal, also lift the lift a little more
    chassis.moveToPoint(1, 24, 3000, {.forwards = false, .maxSpeed = 80});
    chassis.waitUntilDone();
    return;
//  35
    chassis.turnToHeading(-40, 2000);
    // lift.manual(100);
    pros::delay(300);
    // lift.stop();
    chassis.waitUntilDone();
    // Drive into far goal and score single pin
    chassis.arcade(100, 0);
    pros::delay(700);

    chassis.arcade(0, 0);
    pros::delay(200);
    
    // chassis.moveToPoint(0, 25.4, 1000);
    // chassis.waitUntilDone();

    chassis.moveToPose(0.9, 6, -1, 2000, {.forwards = false, .lead = 0.2});
    chassis.waitUntilDone();

    // chassis.moveToPose(3.1, 18.7, 0, 2000, {.forwards = false, .lead = 0.5});
    // chassis.waitUntilDone();
    // if (!followRightWall({.inches = 12.7f, .gapMm = 104, .reverse = true})) return;

    // chassis.moveToPoint(-1.2, 20.5, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 0.5}); //29
    // chassis.waitUntilDone();

    // chassis.swingToHeading(0, DriveSide::LEFT, 2000);
    // chassis.turnToHeading(0, 1000);
    // chassis.waitUntilDone();
    
    // put back if needed
    chassis.arcade(-100, 0);
    pros::delay(100);
    chassis.arcade(0, 0);

    

    for (int i = 0; i<4; i++){
        fast_far_goal();
        pros::delay(500);
    }


    // Front side claw at end
    
}

void old_autonskills() {
    // // run threeStack() for auton skills
    // // threeStack();
    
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
    // Move forward, then turn to face the goal.
    chassis.moveToPoint(0, 17.0, 10000);
    while (intake_pick_up_active()) {
        update_intake_pick_up();
        pros::delay(10);
    }
    chassis.waitUntilDone();

    chassis.turnToHeading(-90, 10000);
    chassis.waitUntilDone();

    // Raise the lift to score while driving into the goal.
    chassis.arcade(100, 0);
    lift.manual(127);
    pros::delay(900);
    lift.stop();
    pros::delay(780);
    chassis.arcade(0,0);

    lift.manual(-80);
    pros::delay(300);
    lift.stop();
    claw.open();

    // go forward and turn to claw matchload single pin
    chassis.moveToPoint(1, 14.5, 3000, {.forwards = false, .maxSpeed = 80});
    pros::delay(50);
    chassis.waitUntilDone();
    lift.lowerUntilStopped();
    chassis.turnToHeading(-180, 3000);
    chassis.waitUntilDone();

    pickUpMatchloadSinglePin();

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
    pros::delay(700);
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
    chassis.moveToPose(-1.5, 3, 0, 1000, {.forwards = false, .lead = 0.25, .maxSpeed = 70});
    chassis.waitUntilDone();
    chassis.arcade(-80, 0);
    pros::delay(188);
    chassis.arcade(0, 0);
    start_intake_pick_up();
    pros::delay(100);
    
    // Far Goal Matchload Code
    for (int i = 0; i < 4; ++i) {
        // Move to the far goal and score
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

        chassis.moveToPoint(0, 26, 5000, {.minSpeed = 75, .earlyExitRange = 1});
        while (intake_pick_up_active()) {
            update_intake_pick_up();
            pros::delay(10);
        }
        chassis.waitUntilDone();
        const int liftStage = i + 1;
        pros::Task raiseLift([liftStage] {
            liftToStage(liftStage);
        }, "Far goal lift");

        chassis.turnToHeading(-30, 2000, {.minSpeed = 75, .earlyExitRange = 3});
        chassis.waitUntilDone();

        chassis.arcade(110, 0);
        pros::delay(700);
        chassis.arcade(0, 0);
        raiseLift.join();
        lift.manual(-80);
        pros::delay(300);
        lift.manual(0);
        claw.open();
        pros::delay(200);

        // Move back to the loader for the next matchload.
        chassis.moveToPose(1, 24, -34.5, 1500,
                           {.forwards = false, .lead = 0.25, .minSpeed = 75, .earlyExitRange = 1});
        lift.lowerUntilStopped();
        chassis.waitUntilDone();

        if (i == 3) {
            pickUpMatchloadSinglePin(1000U, 40, /*trackLeftWall=*/false);
            break;
        }

        // lift.manual(-50);
        // pros::delay(175 * (i + 1));
        // lift.stop();

        match_load_ready();

        // Align with the wall before correcting X.
        chassis.turnToHeading(0, 1000, {.minSpeed = 75, .earlyExitRange = 3});
        chassis.waitUntilDone();
        correctXFromWall(baselineWallDistance);

        chassis.moveToPose(-1.5, 3, 0, 1250,
                           {.forwards = false, .lead = 0.25, .minSpeed = 75, .earlyExitRange = 1});
        chassis.waitUntilDone();

        // Seat the robot in the loader for the next pickup.
        chassis.arcade(-100, 0);
        pros::delay(100);
        chassis.arcade(0, 0);
        start_intake_pick_up();
        pros::delay(100);

        // Correct odometry X at the loader for the next lap.
        correctXFromWall(baselineWallDistance);
    }
    
    // Start at the loader, facing into it.
    chassis.setPose(-1.5, 3, 180);

    // Back out of the loader while facing it, then follow the route to go to toggle
    constexpr int routeMinSpeed = 85;
    constexpr float pointExitInches = 2.0f;
    constexpr float turnExitDegrees = 6.0f;


    chassis.moveToPoint(0, 12, 2000,
                        {.forwards = false, .minSpeed = routeMinSpeed, .earlyExitRange = pointExitInches}, false);
    chassis.turnToHeading(-55,2000,{.minSpeed = routeMinSpeed, .earlyExitRange = turnExitDegrees}, false);
    chassis.moveToPoint(-20.14, 20.24, 5000, {.minSpeed = routeMinSpeed, .earlyExitRange = pointExitInches}, false);
    chassis.swingToHeading(0, DriveSide::RIGHT, 2000,
                           {.minSpeed = routeMinSpeed, .earlyExitRange = turnExitDegrees}, false);
    chassis.moveToPoint(-23.25, 66.0, 2330, {.minSpeed = routeMinSpeed, .earlyExitRange = pointExitInches}, false);
    chassis.turnToHeading(-90, 2000, {}, false);
    // toggle
    toggleDriveSequence();
    // Re-square after contact with the toggle.
    constexpr float middleGoalHeading = -90.0f;
    chassis.turnToHeading(middleGoalHeading, 1500, {}, false);

    // Raise the wrist and lift before driving into the middle goal.
    wrist.moveUP();
    lift.manual(100);
    pros::delay(750);
    lift.stop();

    const auto middlePushStarted = pros::millis();
    while (pros::millis() - middlePushStarted < 2000U) {
        const float headingError = std::remainder(middleGoalHeading - chassis.getPose().theta, 360.0f);
        const int turn = std::isfinite(headingError)
                             ? static_cast<int>(std::round(std::clamp(2.0f * headingError, -15.0f, 15.0f)))
                             : 0;
        chassis.arcade(100, turn);
        pros::delay(20);
    }
    chassis.arcade(0, 0);
    lift.manual(-100);
    pros::delay(270);
    lift.stop();
    claw.open();
    pros::delay(300);
}

//---------------------------------------------------------------------------------//
//                             FUNCTIONS                                          //
//-------------------------------------------------------------------------------//

OpticalColor classifyOpticalHue(double hue) {
    if (!(hue >= 0 && hue < 360)) return OpticalColor::Unknown;
    if (hue <= 30 || hue >= 330) return OpticalColor::Red;
    if (hue >= 40 && hue <= 80) return OpticalColor::Yellow;
    if (hue >= 180 && hue <= 260) return OpticalColor::Blue;
    return OpticalColor::Unknown;
}

// AUTO TOGGLE TO ALLIANCE FOR AUTONS
void auto_Side_Toggle(AllianceColor targetColor) {
    constexpr std::uint32_t timeoutMs = 700;
    constexpr std::uint32_t pollIntervalMs = 2;
    constexpr int outtakeSpeed = 127;
    const OpticalColor target =
        targetColor == AllianceColor::Red ? OpticalColor::Red : OpticalColor::Blue;
    bool readyToDetectTarget = classifyOpticalHue(sideToggleOptical.get_hue()) != target;

    intake.spinOutward(outtakeSpeed);
    const std::uint32_t startedAt = pros::millis();
    while (pros::millis() - startedAt < timeoutMs) {
        pros::delay(pollIntervalMs);
        const OpticalColor color = classifyOpticalHue(sideToggleOptical.get_hue());
        if (color == OpticalColor::Unknown) continue;
        if (color != target) {
            readyToDetectTarget = true;
        } else if (readyToDetectTarget) {
            break;
        }
    }
    intake.stop();
}

void pickupTask() {
    while (intake_pick_up_active()) {
        update_intake_pick_up();
        pros::delay(10);
    }
}

void lowerLiftForNearGoal() {
    lift.manual(-100);
    pros::delay(600);
    lift.stop();
}

void start_intake_pick_up(int stage) {
    if (intake_pick_up_active()) return;

    intakePickupStage = std::clamp(stage, 1, 4);

    claw.open();
    wrist.moveDOWN();
    intake.spinInward();

    intakePickupTracking = false;
    intakePickupStep = 1;
}

namespace {
void liftToStage(int stage) {
    constexpr std::uint32_t stageRaiseMs[] = {175, 400, 650, 950};
    constexpr int stageCount = sizeof(stageRaiseMs) / sizeof(stageRaiseMs[0]);
    if (stage < 1 || stage > stageCount) {
        pros::lcd::print(5, "Invalid lift stage: %d", stage);
        lift.stop();
        return;
    }

    lift.manual(100);
    pros::delay(stageRaiseMs[stage - 1]);
    lift.stop();
}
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

//---------------------------------------------------------------------------------//
//                             BACKUP CODE                                        //
//-------------------------------------------------------------------------------//


void trial_skills() {
    // below is the code that runs the one near goal auton, and then the single pin and then the far goal auton

    // // NEAR GOAL
    // // scoring first on the near goal
    // chassis.moveToPoint(0, 8.8, 1000, {.minSpeed = 80, .earlyExitRange = 1.5});

    // chassis.waitUntilDone();

    // chassis.swingToHeading(-90, DriveSide::LEFT, 1000, {.minSpeed = 70, .earlyExitRange = 4});
    // chassis.waitUntilDone();
    // auto swingPose = chassis.getPose();

    // chassis.moveToPoint(-26, chassis.getPose().y, 1000);
    // // pickup.join();
    // chassis.arcade(100, 0);
    // pros::delay(300);
    // chassis.arcade(0, 0);
    // pros::Task liftDownTask(lowerLiftForNearGoal);
    // chassis.waitUntilDone();

    // Pickup Single Pin

    // coming back to get single pin
    // chassis.moveToPoint(-0.5, chassis.getPose().y, 1000, {.forwards = false});
    // chassis.waitUntilDone();
    // // liftDownTask.join();
    // //chassis.swingToHeading(0, DriveSide::RIGHT, 1000);
    // chassis.turnToHeading(180, 4000);
    // chassis.waitUntilDone();
    // chassis.arcade(100, 0);
    // pros::delay(400);
    // chassis.arcade(0, 0);
    // pros::delay(350);


    // // Go backwards and turn to face the goal, also lift the lift a little more
    // chassis.moveToPoint(1, 22, 3000, {.forwards = false, .maxSpeed = 80});
    // chassis.waitUntilDone();

    // chassis.turnToHeading(-25, 2000);
    // // lift.manual(100);
    // pros::delay(300);
    // // lift.stop();
    // chassis.waitUntilDone();
    // Drive into far goal and score single pin
    // chassis.arcade(100, 0);
    // pros::delay(700);
    // chassis.arcade(40, 0);
    // pros::delay(700);
    // chassis.arcade(0, 0);
    // pros::delay(200);
    // chassis.moveToPoint(0.5, 29, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 0.5}); //29
    // chassis.waitUntilDone();
    // chassis.turnToHeading(0, 1000);
    // chassis.waitUntilDone();
    // chassis.arcade(-100, 0);
    // pros::delay(925);
    // chassis.arcade(0, 0);
    // pros::delay(300);
}
