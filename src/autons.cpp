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
#include <limits>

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
enum class IntakePickupStep {
    Idle, Preparing, PrepSettling, WaitingForObject, Feeding, Lowering, Settling, Gripping, Raising, Finishing
};
enum class IntakePickupMode { Autonomous, Driver };

IntakePickupStep intakePickupStep = IntakePickupStep::Idle;
IntakePickupMode intakePickupMode = IntakePickupMode::Autonomous;
std::uint32_t intakePickupStepStartedMs = 0;
int intakePickupStage = 2;
int driverPickupPrepPower = 0;
constexpr int driverPickupDetectionMaxMm = 50;
constexpr double driverPickupPrepHeightDeg = 45.0;
constexpr double driverPickupPrepToleranceDeg = 5.0;
constexpr int driverPickupPrepMaxPower = 127;
constexpr std::uint32_t driverPickupPrepTimeoutMs = 1500;
constexpr std::uint32_t driverPickupPrepSettleMs = 50;
constexpr std::uint32_t driverPickupPrepSettleTimeoutMs = 500;
constexpr std::uint32_t pickupFeedMs = 1000;
constexpr std::uint32_t driverPickupLowerMs = 100;
constexpr std::uint32_t driverPickupRaiseMs = 200;
constexpr std::uint32_t autonPickupLowerMs = 600;
constexpr std::uint32_t stageRaiseMs[] = {
    175, 400, 650, 950
};
void liftToStage(int stage);

void beginIntakePickupDetection() {
    intake.spinInward();
    intakePickupStep = IntakePickupStep::WaitingForObject;
}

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
        const int leftMm = trackLeftWall ? rightSideDistanceSensor2.get() : PROS_ERR;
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

bool intake_pick_up_active() { return intakePickupStep != IntakePickupStep::Idle; }

void cancel_intake_pick_up() {
    if (!intake_pick_up_active()) return;
    intake.stop();
    lift.stop();
    intakePickupStep = IntakePickupStep::Idle;
}

void start_driver_intake_pick_up() {
    if (intake_pick_up_active()) return;

    intake.stop();
    const auto position = lift.getPositionDegrees();
    if (!position) {
        lift.stop();
        return;
    }

    const double leftError = driverPickupPrepHeightDeg - position->left;
    const double rightError = driverPickupPrepHeightDeg - position->right;
    const bool atHeight = std::fabs(leftError) <= driverPickupPrepToleranceDeg &&
                          std::fabs(rightError) <= driverPickupPrepToleranceDeg;
    if (atHeight) {
        driverPickupPrepPower = 0;
        lift.stop();
    } else {
        driverPickupPrepPower = leftError + rightError >= 0
            ? driverPickupPrepMaxPower : -driverPickupPrepMaxPower;
        if (!lift.manual(driverPickupPrepPower)) {
            lift.stop();
            return;
        }
    }

    intakePickupMode = IntakePickupMode::Driver;
    intakePickupStepStartedMs = pros::millis();
    intakePickupStep = IntakePickupStep::Preparing;
}

void update_intake_pick_up() {
    const std::uint32_t now = pros::millis();
    const std::uint32_t elapsed = now - intakePickupStepStartedMs;
    const bool driverPickup = intakePickupMode == IntakePickupMode::Driver;
    const auto lowerMs = driverPickup ? driverPickupLowerMs : autonPickupLowerMs;
    const auto raiseMs = driverPickup ? driverPickupRaiseMs : stageRaiseMs[intakePickupStage - 1];

    if (intakePickupStep == IntakePickupStep::Preparing) {
        const auto position = lift.getPositionDegrees();
        if (!position) {
            cancel_intake_pick_up();
            return;
        }

        // Either encoder can pass the target band between loop iterations.
        const double lowestPosition = std::min(position->left, position->right);
        const double highestPosition = std::max(position->left, position->right);
        const bool stillRaising = driverPickupPrepPower > 0 &&
            lowestPosition < driverPickupPrepHeightDeg - driverPickupPrepToleranceDeg;
        const bool stillLowering = driverPickupPrepPower < 0 &&
            highestPosition > driverPickupPrepHeightDeg + driverPickupPrepToleranceDeg;
        if (stillRaising || stillLowering) {
            if (elapsed >= driverPickupPrepTimeoutMs) cancel_intake_pick_up();
            return;
        }

        lift.stop();
        intakePickupStep = IntakePickupStep::PrepSettling;
        intakePickupStepStartedMs = now;

    } else if (intakePickupStep == IntakePickupStep::PrepSettling) {
        if (elapsed < driverPickupPrepSettleMs) return;
        if (!lift.isStationary()) {
            if (elapsed >= driverPickupPrepSettleTimeoutMs) cancel_intake_pick_up();
            return;
        }

        wrist.moveDOWN();
        claw.open();
        beginIntakePickupDetection();

    } else if (intakePickupStep == IntakePickupStep::WaitingForObject) {
        const int distance = objectSensor.get(); // Port 4, millimeters.
        const bool objectDetected =
            distance != PROS_ERR && distance > 0 &&
            (driverPickup ? distance <= driverPickupDetectionMaxMm
                          : distance < constants::objectDetectionMaxMm);
        if (objectDetected) {
            intakePickupStep = IntakePickupStep::Feeding;
            intakePickupStepStartedMs = now;
        }

    } else if (intakePickupStep == IntakePickupStep::Feeding && elapsed >= pickupFeedMs) {
        intake.stop();
        lift.manual(-100);
        intakePickupStep = IntakePickupStep::Lowering;
        intakePickupStepStartedMs = now;

    } else if (intakePickupStep == IntakePickupStep::Lowering && elapsed >= lowerMs) {
        lift.stop();
        intakePickupStep = IntakePickupStep::Settling;
        intakePickupStepStartedMs = now;

    } else if (intakePickupStep == IntakePickupStep::Settling && elapsed >= 20U) {
        claw.close();
        intakePickupStep = IntakePickupStep::Gripping;
        intakePickupStepStartedMs = now;

    } else if (intakePickupStep == IntakePickupStep::Gripping && elapsed >= 120U) {
        // Give the pneumatic claw time to close before raising the lift.
        lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
        if (driverPickup) wrist.moveUP();
        lift.manual(100);
        intakePickupStep = IntakePickupStep::Raising;
        intakePickupStepStartedMs = now;

    } else if (intakePickupStep == IntakePickupStep::Raising && elapsed >= raiseMs) {
        lift.stop();
        if (!driverPickup) wrist.moveUP();
        intakePickupStep = IntakePickupStep::Finishing;
        intakePickupStepStartedMs = now;

    } else if (intakePickupStep == IntakePickupStep::Finishing && elapsed >= 250U) {
        intakePickupStep = IntakePickupStep::Idle;
    }
}

namespace {
bool waitForIntakePickupDetection() {
    const auto detectionStart = pros::millis();
    while (intakePickupStep == IntakePickupStep::WaitingForObject ||
           intakePickupStep == IntakePickupStep::Feeding) {
        if (intakePickupStep == IntakePickupStep::WaitingForObject &&
            pros::millis() - detectionStart >= 10000U) {
            cancel_intake_pick_up();
            return false;
        }
        update_intake_pick_up();
        if (intakePickupStep != IntakePickupStep::Lowering) pros::delay(10);
    }
    return true;
}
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
        const int sideMm = useRightSensor ? rightMm : rightSideDistanceSensor2.get();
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
    
    // start_intake_pick_up(4);
    // if (!waitForIntakePickupDetection()) return;

    // pros::Task pickup(pickupTask);

    chassis.moveToPoint(0, 10, 1000, {.minSpeed = 80, .earlyExitRange = 1.5});

    chassis.swingToHeading(-90, DriveSide::LEFT, 1000, {.minSpeed = 70, .earlyExitRange = 4});
    auto swingPose = chassis.getPose();

    chassis.moveToPoint(-25, 14.5, 1000,
                        {.minSpeed = 100, .earlyExitRange = 1.5}, false);
    chassis.arcade(100, 0);
    pros::delay(300);
    chassis.arcade(0, 0);
    // pros::Task liftDownTask(lowerLiftForNearGoal);
    
    chassis.moveToPoint(-0.5, 14.5, 1000, {.forwards = false});
    chassis.waitUntilDone();
    // liftDownTask.join();
}

void fast_far_goal(){
    
    // start_intake_pick_up(3);
    // if (!waitForIntakePickupDetection()) return;
    // pros::Task pickup(pickupTask);

    // Curve into the approach, then follow the right wall forward.
    chassis.arcade(80, -10);
    pros::delay(400);
    chassis.arcade(0, 0);
    TwoDSensorWallFollow(rightSideDistanceSensor2, rightSideDistanceSensor, 1.5f, 420.0f);

    // // arcade into the goal
    // chassis.arcade(100, 0);
    // pros::delay(200);
    // chassis.arcade(0, 0);

    
    // go forward a little
    chassis.arcade(-100, 0);
    pros::delay(300);
    chassis.arcade(0, 0);


    // Back into the loader along the right wall.
    // chassis.moveToPose(0, 3, 0, 2000,
    //                    {.forwards = false, .lead = 0.3f, .minSpeed = 60, .earlyExitRange = 0.3f}, false);
    // chassis.arcade(-100, 0);
    // pros::delay(300);
    // chassis.arcade(0, 0);
    TwoDSensorWallFollow(rightSideDistanceSensor2, rightSideDistanceSensor, -1.0f, 115.0f);


    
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
    
}

bool TestWallFollow(float targetGapMm, float travelInches, pros::Distance& sensor, float targetHeading) {
    constexpr uint32_t timeoutMs = 2000;
    const uint32_t startMs = pros::millis();
    // Positive steering turns right. Mirror the correction for a left wall.
    const bool left = &sensor == &rightSideDistanceSensor2;
    const int side = left ? -1 : 1;
    const auto start = chassis.getPose();
    bool success = false;

    if ((!left && &sensor != &rightSideDistanceSensor) ||
        !std::isfinite(targetGapMm) || targetGapMm <= 0 ||
        !std::isfinite(travelInches) || travelInches == 0) {
        chassis.arcade(0, 0, true);
        return false;
    }

    const int direction = travelInches < 0 ? -1 : 1;
    while (pros::millis() - startMs < timeoutMs) {
        const int readingMm = sensor.get();
        if (!isValidSideDistance(readingMm)) break;

        const auto pose = chassis.getPose();
        const float traveled = std::hypot(pose.x - start.x, pose.y - start.y);
        const float headingError = std::remainder(targetHeading - pose.theta, 360.0f);

        const float wallAngleRad = lemlib::degToRad(-headingError);
        const float cosAngle = std::cos(wallAngleRad);
        const float sensorGapMm = readingMm * cosAngle;
        // Project the sensor-to-center displacement onto the wall normal.
        const float centerGapMm = sensorGapMm + constants::wallFollowSensorLateralOffsetMm * cosAngle
                                  + side * constants::wallFollowSensorForwardOffsetMm * std::sin(wallAngleRad);
        const float error = centerGapMm - targetGapMm;

        const float remaining = std::abs(travelInches) - traveled;
        if (remaining <= 0) {
            success = std::abs(error) <= 5;
            break;
        }

        const float wallTurn = direction * side * constants::wallFollow_kP * error;
        const float headingTurn = constants::wallHeading_kP * headingError;
        const int turn = std::lround(std::clamp(wallTurn + headingTurn, -25.0f, 25.0f));
        const int speed = std::lround(std::clamp(remaining * 14, 18.0f, 75.0f));
        if (pros::millis() - startMs >= timeoutMs) break;
        chassis.arcade(direction * speed, turn, true);
        const uint32_t elapsedMs = pros::millis() - startMs;
        if (elapsedMs >= timeoutMs) break;
        pros::delay(std::min<uint32_t>(10, timeoutMs - elapsedMs));
    }
    chassis.arcade(0, 0, true);
    return success;
}

bool TwoDSensorWallFollow(pros::Distance& frontSensor, pros::Distance& rearSensor,
                               float travelSeconds, float targetGapMm) {
    const double requestedMs = std::ceil(std::abs(static_cast<double>(travelSeconds)) * 1000.0);
    if (&frontSensor == &rearSensor || !std::isfinite(requestedMs) || requestedMs == 0 ||
        requestedMs >= std::numeric_limits<std::uint32_t>::max() ||
        !std::isfinite(targetGapMm) || targetGapMm <= 0) {
        chassis.arcade(0, 0, true);
        return false;
    }

    constexpr float sensorSpacingMm = 8.0f * 25.4f;
    constexpr float turnPerMm = 0.3f;//p term on distance
    constexpr float turnPerRadian = 120.0f;// p term on angle
    constexpr int drivePower = 60;
    constexpr float maxTurn = 18.0f;
    const int direction = travelSeconds < 0 ? -1 : 1;
    const auto durationMs = static_cast<std::uint32_t>(requestedMs);
    const auto startMs = pros::millis();
    int frontMm = PROS_ERR;
    int rearMm = PROS_ERR;

    while (pros::millis() - startMs < durationMs) {
        frontMm = frontSensor.get();
        rearMm = rearSensor.get();
        if (!isValidSideDistance(frontMm) || !isValidSideDistance(rearMm)) break;

        const auto elapsedMs = pros::millis() - startMs;
        if (elapsedMs >= durationMs) break;
        const auto remainingMs = durationMs - elapsedMs;

        // The average tells us how far we are from the wall.
        const float gapErrorMm = (frontMm + rearMm) / 2.0f - targetGapMm;
        // The difference tells us how much the nose points away from the right wall.
        const float angleErrorRad = std::atan((frontMm - rearMm) / sensorSpacingMm);
        // In reverse, the rear leads, so the gap correction changes sign.
        const float steering = direction * turnPerMm * gapErrorMm + turnPerRadian * angleErrorRad;

        chassis.arcade(direction * drivePower,
                       std::lround(std::clamp(steering, -maxTurn, maxTurn)), true);
        pros::delay(std::min<std::uint32_t>(10, remainingMs));
    }

    chassis.arcade(0, 0, true);
    return isValidSideDistance(frontMm) && isValidSideDistance(rearMm) &&
           std::abs(frontMm - targetGapMm) <= constants::wallToleranceMm &&
           std::abs(rearMm - targetGapMm) <= constants::wallToleranceMm;
}

void autonskills2() {
    chassis.setPose(0,0,0);
    
    fast_near_goal();
    
    // Single Pin
    chassis.turnToHeading(180, 4000, {.minSpeed = 60, .earlyExitRange = 1.0f});

    // move backwards to the goal
    // TODO: probably change the timeout, haven't though much about it
    chassis.moveToPose(0.0f, -3.0f, 180.0f, 1000, {
        .maxSpeed = 80, .minSpeed = 60
    });
    chassis.waitUntilDone();

    // Go forwards out of the loader
    chassis.arcade(-80, 4);
    pros::delay(400);
    chassis.arcade(0, 0);

    // Turn, approach, and drive into the goal
    chassis.turnToPoint(-9.8f, 26.0f, 2000, {.minSpeed = 40, .earlyExitRange = 3.0f}, false);
    chassis.moveToPoint(-9.8f, 26.0f, 3000,
                        {.forwards = true, .maxSpeed = 80, .minSpeed = 60, .earlyExitRange = 1.5f}, false);
    chassis.arcade(100, 0);
    pros::delay(500);
    chassis.arcade(0, 0);
    // lift.manual(100);
    // pros::delay(300);
    // lift.stop();

    chassis.arcade(-100, 0);
    pros::delay(300);
    chassis.arcade(0, 0);


    // Back into the loader
    chassis.moveToPose(0, 3, 0, 2000,
                       {.forwards = false, .lead = 0.3f, .minSpeed = 60, .earlyExitRange = 0.3f}, false);
    chassis.arcade(-100, 0);
    pros::delay(300);
    chassis.arcade(0, 0);

    // TestWallFollow(108 + constants::wallFollowSensorLateralOffsetMm, -13, rightSideDistanceSensor, 0);

    
    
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
    if (!waitForIntakePickupDetection()) return;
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
        if (!waitForIntakePickupDetection()) return;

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
    intakePickupMode = IntakePickupMode::Autonomous;

    claw.open();
    wrist.moveDOWN();
    beginIntakePickupDetection();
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
