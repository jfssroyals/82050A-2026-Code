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
extern lemlib::ExpoDriveCurve steerCurve;
ASSET(new_three_stack_to_goal_txt);
ASSET(skills_to_goal_txt);
ASSET(skills_to_loader_txt);
ASSET(skills_to_toggle_txt);
ASSET(skills_toggle_to_mid_goal_txt);

//----------------
// ---- WALL AND STACK HELPERS ----
//----------------
namespace {
constexpr int wallDistanceToXSign = -1;

constexpr int stackSearchMaxMm = 800;

int readStableWallDistanceMm() {
    int samples[5];
    for (int i = 0; i < 5; ++i) {
        if (i > 0) pros::delay(25);
        samples[i] = rightSideDistanceSensor.get();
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
    Idle, Preparing, PrepSettling, WaitingForObject, Feeding, Lowering, Settling, Gripping, Raising
};

IntakePickupStep intakePickupStep = IntakePickupStep::Idle;
std::uint32_t intakePickupStepStartedMs = 0;
int driverPickupPrepPower = 0;
constexpr int driverPickupDetectionMaxMm = 50;
constexpr double driverPickupPrepHeightDeg = 185.0;
constexpr double driverPickupPrepToleranceDeg = 5.0;
constexpr int driverPickupPrepMaxPower = 127;
constexpr std::uint32_t driverPickupPrepTimeoutMs = 1500;
constexpr std::uint32_t driverPickupPrepSettleMs = 50;
constexpr std::uint32_t driverPickupPrepSettleTimeoutMs = 500;
constexpr std::uint32_t intakePickupDetectionTimeoutMs = 10000;
constexpr std::uint32_t driverPickupFeedMs = 650;
constexpr std::uint32_t autonPickupFeedMs = 800;
std::uint32_t intakePickupFeedMs = driverPickupFeedMs;
constexpr std::uint32_t pickupLowerMs = 600;
constexpr std::uint32_t pickupRaiseMs = 200;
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
        if (trackLeftWall) {
            const int leftMm = frontDistanceSensor.get();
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

static void startPreparedIntakePickup(std::uint32_t feedMs) {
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
        lift.manual(driverPickupPrepPower);
    }

    intakePickupFeedMs = feedMs;
    intakePickupStepStartedMs = pros::millis();
    intakePickupStep = IntakePickupStep::Preparing;
}

void start_driver_intake_pick_up() {
    startPreparedIntakePickup(driverPickupFeedMs);
}

void update_intake_pick_up() {
    const std::uint32_t now = pros::millis();
    const std::uint32_t elapsed = now - intakePickupStepStartedMs;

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
            distance != PROS_ERR && distance > 0 && distance <= driverPickupDetectionMaxMm;
        if (objectDetected) {
            intakePickupStep = IntakePickupStep::Feeding;
            intakePickupStepStartedMs = now;
        }

    } else if (intakePickupStep == IntakePickupStep::Feeding && elapsed >= intakePickupFeedMs) {
        lift.manual(-100);
        intakePickupStep = IntakePickupStep::Lowering;
        intakePickupStepStartedMs = now;

    } else if (intakePickupStep == IntakePickupStep::Lowering && elapsed >= pickupLowerMs) {
        lift.stop();
        intakePickupStep = IntakePickupStep::Settling;
        intakePickupStepStartedMs = now;

    } else if (intakePickupStep == IntakePickupStep::Settling && elapsed >= 20U) {
        claw.close();
        intakePickupStep = IntakePickupStep::Gripping;
        intakePickupStepStartedMs = now;

    } else if (intakePickupStep == IntakePickupStep::Gripping && elapsed >= 120U) {
        // Give the pneumatic claw time to close before moving the wrist.
        lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
        wrist.moveUP();
        // Raise the lift for clearance while the wrist cylinder moves.
        lift.manual(100);
        intakePickupStep = IntakePickupStep::Raising;
        intakePickupStepStartedMs = pros::millis();
        intake.stop();
    } else if (intakePickupStep == IntakePickupStep::Raising && elapsed >= pickupRaiseMs) {
        lift.stop();
        intakePickupStep = IntakePickupStep::Idle;
    }
}

namespace {
bool waitForIntakePickupDetection() {
    const auto detectionStart = pros::millis();
    while (intakePickupStep == IntakePickupStep::WaitingForObject ||
           intakePickupStep == IntakePickupStep::Feeding) {
        if (intakePickupStep == IntakePickupStep::WaitingForObject &&
            pros::millis() - detectionStart >= intakePickupDetectionTimeoutMs) {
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

void new_three_stack() {
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);
    chassis.setPose(0, 0, 0);

    // curve into goal and score single pin
    chassis.arcade(127, 110, true);
    pros::delay(550);
    chassis.arcade(40, 10, true);
    pros::delay(500);
    chassis.arcade(0, 0, true);
    claw.open();

    // move to side stack before doing grabbing motion
    chassis.moveToPoint(5.5, 12.1, 1000);
    chassis.waitUntilDone();
    chassis.turnToPoint(14.7, 4.7, 500);
    chassis.waitUntilDone();
    chassis.moveToPoint(14.7, 4.7, 1000);
    chassis.waitUntilDone();

    // Project the claw sensor reading onto the wall normal before looking for a dip.
    constexpr float wallHeading = 180.0f;
    const auto wallNormalMm = [&] {
        const float angle = lemlib::degToRad(chassis.getPose().theta - wallHeading);
        return (distanceSensor.get() + 7.5f * 25.4f) * std::cos(angle);
    };
    const float backgroundMm = wallNormalMm();
    chassis.tank(40, -40, true);
    for (const auto start = pros::millis();
         pros::millis() - start < 800;
         pros::delay(5)) {
        if (backgroundMm - wallNormalMm() >= 10.0f) break;
    }
    chassis.tank(-30, 30, true);
    pros::delay(100);
    chassis.arcade(40, 0, true);
    pros::delay(200);
    lift.manual(-20);
    chassis.arcade(40, 20, true);
    pros::delay(300);
    chassis.arcade(0, 0);
    claw.close();

    //5.5, 12.1, 78.8

    //4.8, 11.4, 128.6

    //14.5, 3.3

    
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
    chassis.arcade(127, -79, true);
    pros::delay(100);
    lift.unfold(wrist, 300);
    // Finish the 1000 ms drive after the 300 ms lift raise.
    pros::delay(600); //800
    chassis.arcade(0, 0, true);
    lift.stop();
    chassis.arcade(127, 0, true);
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    lift.manual(-40);//-40
    pros::delay(500);
    lift.stop();
    pros::delay(100);
    claw.open();
    pros::delay(200);
    chassis.arcade(0, 0, true);
    pros::delay(300);
    return;      
    
    // Going into first stack
    chassis.moveToPoint(-6.6, 17.0, 1000, {.forwards = false, .minSpeed = 30, .earlyExitRange = 0.5}, false);
    // Swing 60 degrees clockwise around the right side.
    const float swingHeading = chassis.getPose().theta + 60.0f;
    chassis.swingToHeading(swingHeading, lemlib::DriveSide::RIGHT, 1500,
                           {.direction = lemlib::AngularDirection::CW_CLOCKWISE}, false);

    // Forward before curving.
    chassis.moveToPoint(-6, 19, 1000, {.minSpeed = 30, .earlyExitRange = 0.5}, false);
    // return;
    chassis.arcade(55, 51, true);
    pros::delay(800);
    chassis.arcade(0, 0, true);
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
    chassis.arcade(127, 0, true);
    pros::delay(600);
    chassis.arcade(0, 0, true);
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
    chassis.arcade(62, 0, true);
    pros::delay(700);
    lift.stop();
    chassis.arcade(0, 0, true);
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
    chassis.arcade(127, 0, true);
    pros::delay(300);
    lift.stop();
    pros::delay(550);
    chassis.arcade(16, 0, true);
    lift.manual(-80);
    pros::delay(300);
    lift.manual(0);
    claw.open();
    pros::delay(500);
    
    // Auton skills part
    chassis.arcade(-62, 0, true);
    pros::delay(300);
    chassis.arcade(0, 0, true);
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
        const bool useRightSensor = rightMm < 9999;
        const int sideMm = useRightSensor ? rightMm : frontDistanceSensor.get();
        const float heading = chassis.getPose().theta;
        float headingOffset = 0.0f;
        if (sideMm < 9999) {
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
        // Preserve the original response to the live heading correction.
        const int linearTurn = static_cast<int>(std::round(steerCurve.curve(turn)));
        chassis.arcade(-36, linearTurn, true);
        pros::delay(20);
    }
    chassis.arcade(0, 0, true);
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

static void dropStack() {
    lift.manual(-80);
    pros::delay(300);
    lift.stop();
    claw.open();
    pros::delay(100);
    lift.getMotorGroup().move_absolute(185, 90);
}

void fast_near_goal() {
    startPreparedIntakePickup(autonPickupFeedMs);
    const auto pickupStart = pros::millis();
    while (intake_pick_up_active() && intakePickupStep != IntakePickupStep::Feeding) {
        if (pros::millis() - pickupStart >= intakePickupDetectionTimeoutMs) {
            // if pickup fails, just continue
            cancel_intake_pick_up();
        }
        update_intake_pick_up();
        if (intakePickupStep != IntakePickupStep::Feeding) pros::delay(5);
    }

    // Finish pickup during the first drive
    chassis.moveToPoint(0, 9, 2000, {.minSpeed = 80, .earlyExitRange = 1.5});
    pickupTask();
    chassis.waitUntilDone();
    
    // Start lifting up
    liftToStage(lift, 5);

    chassis.swingToHeading(-90, DriveSide::LEFT, 1000, {.minSpeed = 80, .earlyExitRange = 4});
    while (chassis.isInMotion()) {
        lift.updatePositionMove();
        pros::delay(10);
    }
    chassis.waitUntilDone();

    // Start moving towards goal
    chassis.moveToPoint(-27, 12.5, 1000,
                        {.maxSpeed = 70, .minSpeed = 40, .earlyExitRange = 2});
    while (lift.updatePositionMove() == Lift::PositionMoveStatus::Moving) {
        pros::delay(10);
    }
    chassis.waitUntilDone();

    chassis.arcade(40, 0, true);
    pros::delay(400);
    chassis.arcade(0, 0, true);

    dropStack();
}

// Use with the sensors square to perpendicular reference walls.
// X and Y are the robot center's distances from those walls.
static bool resetPoseWithDistSensors(int sideMm, int frontMm) {
    constexpr float sideSensorOffsetIn = 6.5f;
    constexpr float frontSensorOffsetIn = 3.5f;

    const float x = sideMm / 25.4f + sideSensorOffsetIn;
    const float y = frontMm / 25.4f + frontSensorOffsetIn;
    chassis.setPose(-x, y, chassis.getPose().theta);
    return true;
}

static void driveSkillsWithHeading(int throttle, float heading, std::uint32_t durationMs) {
    const auto started = pros::millis();
    while (pros::millis() - started < durationMs) {
        const float error = std::remainder(heading - chassis.getPose().theta, 360.0f);
        const int turn = std::abs(error) <= 2.0f
                             ? 0
                             : std::lround(std::clamp(error, -10.0f, 10.0f));
        chassis.arcade(throttle, turn, true);
        pros::delay(10);
    }
    chassis.arcade(0, 0, true);
}

void autonskills2() {
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);

    // Use the skills heading frame, with the far-goal wall parallel to 0 degrees.
    chassis.setPose(0, 0, 0);
    
    fast_near_goal();
    chassis.moveToPoint(-2.0, 12.0, 2000, {.forwards = false, .maxSpeed = 80});
    // Lower to the bottom stop and reset the lift encoders.
    lift.home();
    // Single Pin loader
    chassis.turnToHeading(180, 750, {.maxSpeed = 40});
    chassis.waitUntilDone();

    // move backwards to the loader
    chassis.arcade(40, 0, true);
    pros::delay(750);
    chassis.arcade(0,0, true);

    // grab single pin
    claw.close();
    pros::delay(100);

    // back out of loader
    chassis.arcade(-40, -30, true);
    pros::delay(300);
    // turn towards and then go to goal
    chassis.turnToHeading(0, 1000, {.maxSpeed = 60});
    chassis.waitUntilDone();
    resetPoseWithDistSensors(rightSideDistanceSensor.get(), frontDistanceSensor.get());
    chassis.follow(skills_to_goal_txt, 6.0f, 4000, true);
    chassis.waitUntilDone();
    driveSkillsWithHeading(40, -55.0f, 750);

    // score single pin
    claw.open();

    // far goal scroe cycling
    for (int cycle = 0; cycle < 4; ++cycle) {
        // back to loader
        chassis.arcade(-30, 0, true);
        pros::delay(300);
        chassis.follow(skills_to_loader_txt, 6.0f, 4000, false);
        chassis.waitUntilDone();
        driveSkillsWithHeading(-40, 0.0f, 900);

        // intake
        startPreparedIntakePickup(autonPickupFeedMs);
        const auto pickupStart = pros::millis();
        while (intake_pick_up_active() && intakePickupStep != IntakePickupStep::Feeding) {
            if (pros::millis() - pickupStart >= intakePickupDetectionTimeoutMs) {
                // if pickup fails, just continue
                cancel_intake_pick_up();
            }
            update_intake_pick_up();
            if (intakePickupStep != IntakePickupStep::Feeding) pros::delay(5);
        }

        // get off loader and then do distance position reset
        chassis.arcade(40, 0, true);
        const auto driveStart = pros::millis();
        while (pros::millis()   - driveStart < 300U) {
            if (intake_pick_up_active()) update_intake_pick_up();
            pros::delay(10);
        }
        chassis.arcade(0, 0, true);
        chassis.turnToHeading(0, 250, {.maxSpeed = 60});
        while (chassis.isInMotion()) {
            update_intake_pick_up();
            pros::delay(10);
        }
        resetPoseWithDistSensors(rightSideDistanceSensor.get(), frontDistanceSensor.get());

        const int scoringStage = cycle + 2;
        bool liftStarted = cycle == 3;
        if (liftStarted) {
            // for the last cycle the we should wait for intake pickup to finish before moving to goal

            pickupTask();
            // Start lifting up
            liftToStage(lift, scoringStage);
        }

        // to goal
        chassis.follow(skills_to_goal_txt, 6.0f, 4000, true);
        while (chassis.isInMotion()) {
            if (intake_pick_up_active()) update_intake_pick_up();
            else if (!liftStarted) {
                // Start lifting up
                liftToStage(lift, scoringStage);
                liftStarted = true;
            }
            lift.updatePositionMove();
            pros::delay(10);
        }
        while (lift.updatePositionMove() == Lift::PositionMoveStatus::Moving) {
            pros::delay(10);
        }
        chassis.waitUntilDone();
        driveSkillsWithHeading(40, -55.0f, 750 + 25 * (cycle + 1) * (cycle + 1));

        dropStack();
    }

    // Back clear of the goal before turning.
    chassis.arcade(-40, 0, true);
    pros::delay(350);
    chassis.arcade(0, 0, true);

    // Face the loader with the claw, then drive toward it.
    constexpr float loaderX = -11.0f;
    constexpr float loaderY = 10.0f;
    chassis.turnToPoint(loaderX, loaderY, 1000,
                        {.forwards = true, .maxSpeed = 55});
    chassis.waitUntilDone();
    chassis.moveToPoint(loaderX, loaderY, 1500,
                        {.forwards = true, .maxSpeed = 45,
                        .minSpeed = 30, .earlyExitRange = 3.0f});
    claw.open();
    lift.home();
    chassis.waitUntilDone();
    chassis.arcade(30, 0, true);
    pros::delay(250);
    chassis.arcade(0, 0, true);

    // claw pickup
    claw.close();

    // Let the claw close, then back out and follow the arc to the toggle.
    pros::delay(200);
    chassis.follow(skills_to_toggle_txt, 12.0f, 6000, false);
    chassis.waitUntilDone();
    chassis.arcade(-35, 0, true);
    pros::delay(400);
    chassis.arcade(0, 0, true);

    // Do the toggle here
    // spin intake

    chassis.follow(skills_toggle_to_mid_goal_txt, 12.0f, 5000, true);
    chassis.waitUntilDone();

    // the rest of this does not work, have to fix

    // lift a bit more here
    liftToStage(lift, 3);
    chassis.arcade(35, 0, true);
    pros::delay(400);
    chassis.arcade(0, 0, true);
    lift.stop();

    return;
}

bool old_autonskills() {
    if (!lift.homeIfNeeded()) return false;

    // // run threeStack() for auton skills
    // // threeStack();
    
    chassis.setPose(0, 0, 0);

    const int baselineWallDistance = readStableWallDistanceMm();


    // Near Goal Matcalshload Code

    start_intake_pick_up();
    if (!waitForIntakePickupDetection()) return false;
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
        if (!waitForIntakePickupDetection()) return false;

        chassis.moveToPoint(0, 26, 5000, {.minSpeed = 75, .earlyExitRange = 1});
        while (intake_pick_up_active()) {
            update_intake_pick_up();
            pros::delay(10);
        }
        chassis.waitUntilDone();
        if (!liftToStage(lift, i + 2)) return false;
        using LiftMove = Lift::PositionMoveStatus;

        chassis.turnToHeading(-30, 2000, {.minSpeed = 75, .earlyExitRange = 3});
        while (chassis.isInMotion() && lift.positionMoveStatus() == LiftMove::Moving) {
            lift.updatePositionMove();
            pros::delay(10);
        }
        chassis.waitUntilDone();
        if (lift.positionMoveStatus() == LiftMove::Failed) return false;

        chassis.arcade(110, 0);
        const auto pushStartedAt = pros::millis();
        while (pros::millis() - pushStartedAt < 700U) {
            if (lift.updatePositionMove() == LiftMove::Failed) break;
            pros::delay(10);
        }
        chassis.arcade(0, 0);
        while (lift.positionMoveStatus() == LiftMove::Moving) {
            lift.updatePositionMove();
            pros::delay(10);
        }
        if (lift.positionMoveStatus() != LiftMove::Reached) return false;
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
    return true;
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

void start_intake_pick_up() {
    if (intake_pick_up_active()) return;

    intakePickupFeedMs = autonPickupFeedMs;
    claw.open();
    wrist.moveDOWN();
    beginIntakePickupDetection();
}

bool liftToStage(Lift& targetLift, int stage) {
    if (stage < 1 || stage > static_cast<int>(constants::liftStageDegrees.size())) {
        pros::lcd::print(5, "Invalid lift stage: %d", stage);
        targetLift.stop();
        return false;
    }

    return targetLift.startPositionMove(constants::liftStageDegrees[stage - 1]);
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
