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
#include <cstdio>
#include <cstdint>

extern pros::Distance sideDistanceSensor;
extern pros::Imu imu;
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
pros::Distance leftSideDistanceSensor(6);

bool isValidSideDistance(int distanceMm) {
    return distanceMm != PROS_ERR && distanceMm > 0 && distanceMm < 9999;
}

int readStableWallDistanceMm() {
    int samples[5];
    for (int i = 0; i < 5; ++i) {
        if (i > 0) pros::delay(25);
        samples[i] = sideDistanceSensor.get();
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

void driveIntoSinglePinLoader(std::uint32_t driveTimeMs, int pickupThrottle, bool trackLeftWall) {
    // Face the loader and open claw
    chassis.turnToHeading(180, 3000);
    chassis.waitUntilDone();
    claw.open();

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

void autonskills() {
    // Earlier skills stages are disabled for this route test.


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
    constexpr std::uint32_t farGoalLiftRaiseMs[] = {175, 400, 650, 950};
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
        const std::uint32_t liftRaiseMs = farGoalLiftRaiseMs[i];
        pros::Task raiseLift([liftRaiseMs] {
            lift.manual(100);
            pros::delay(liftRaiseMs);
            lift.stop();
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
    pros::delay(500);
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
    // Backward: 920 ms total, slowing down before reversing.
    chassis.arcade(-127, 0);
    pros::delay(670);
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

namespace {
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

    // Turn until the middle claw sensor detects a target in range.
    while (pros::millis() - start < searchTimeoutMs &&
           !controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
        const int center = distanceSensor.get();
        if (center == PROS_ERR) break;

        const double heading = limitedHeading ? chassis.getPose().theta : 0;
        const bool inRange = !limitedHeading ||
            headingInRange(heading, referenceHeading, headingTolerance);
        if (center > 0 && center <= stackSearchMaxMm && inRange) {
            // Save the heading while the target is in the middle sensor beam.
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

    // Brake even if the search timed out or the driver cancelled it.
    leftMotors.brake();
    rightMotors.brake();
    pros::delay(100);
    if (found && limitedHeading) {
        found = headingInRange(chassis.getPose().theta, referenceHeading, headingTolerance);
    }
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    return found;
}
} // namespace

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

namespace {
namespace smartStack {
constexpr bool enableAutomaticPickup = false;
constexpr int centerOffsetMm = 5;
constexpr int maxCenterMm = 800;
constexpr int maxSideMm = 600;
constexpr int maxCenterSpreadMm = 65;
constexpr int maxSideSpreadMm = 55;
constexpr int sideTargetToleranceMm = 160;
constexpr int recoverySideRangeMm = 350;
constexpr int alignmentDeadbandMm = 35;
constexpr int largeMisalignmentMm = 120;
constexpr int mediumDistanceMm = 380;
constexpr int closeDistanceMm = 220;
constexpr int finalApproachMm = 145;
constexpr int pickupDistanceMm = 45;
constexpr int maxForward = 127;
constexpr int farPower = 127;
constexpr int mediumPower = 94;
constexpr int closePower = 71;
constexpr int correctionPower = 62;
constexpr int finalPower = 56;
constexpr int normalMaxSteering = 8;
constexpr int correctionMaxSteering = 14;
constexpr int recoveryMaxSteering = 9;
constexpr int finalMaxSteering = 1;
constexpr int steeringStep = 2;
constexpr double headingGain = 1.5;
constexpr double approachSteeringScale = 0.79375;
constexpr double finalSteeringScale = 0.9525;
constexpr double headingDeadbandDeg = 1.0;
constexpr double smallHeadingStepDeg = 3.0;
constexpr double largeHeadingStepDeg = 10.0;
constexpr double recoveryHeadingStepDeg = 6.0;
constexpr double maxHeadingOffsetDeg = 35.0;
constexpr int sideVoteSign = 1; // Inverts the side-sensor votes only.
constexpr int smallVoteSamples = 4;
constexpr int largeVoteSamples = 5;
constexpr int reversalSamples = 7;
constexpr int missingSideSamples = 3;
constexpr int pickupSamples = 3;
constexpr int liftPower = 127;
constexpr std::uint32_t clawCloseMs = 275;
constexpr std::uint32_t liftRaiseMs = 300;
constexpr std::uint32_t sampleMs = 20;
constexpr std::uint32_t settleMs = 250;
constexpr std::uint32_t telemetryMs = 100;
constexpr std::uint32_t approachTimeoutMs = 6000;

enum class Mode { NormalApproach, Correction, Recovery, FinalApproach, Pickup, Complete, Failed };

const char* modeName(Mode mode) {
    switch (mode) {
        case Mode::NormalApproach: return "NORMAL_APPROACH";
        case Mode::Correction: return "CORRECTION";
        case Mode::Recovery: return "RECOVERY";
        case Mode::FinalApproach: return "FINAL_APPROACH";
        case Mode::Pickup: return "PICKUP";
        case Mode::Complete: return "COMPLETE";
        case Mode::Failed: return "FAILED";
    }
    return "UNKNOWN";
}

struct DistanceFilter {
    static constexpr int windowSize = 3;
    int samples[windowSize]{};
    int next = 0;
    int count = 0;
    int confidence = 0;
    int misses = 0;
    int raw = 0;
    int median = 0;

    bool read(pros::Distance& sensor, int maxMm, int maxSpreadMm) {
        raw = sensor.get();
        if (raw == PROS_ERR || raw <= 0 || raw > maxMm) {
            count = 0;
            confidence = 0;
            median = 0;
            // A sensor error is different from a working beam returning no nearby target.
            misses = raw == PROS_ERR || raw < 0 ? 0 : std::min(misses + 1, missingSideSamples);
            return false;
        }

        misses = 0;
        samples[next] = raw;
        next = (next + 1) % windowSize;
        count = std::min(count + 1, windowSize);
        if (count < windowSize) return false;

        int sorted[windowSize];
        std::copy_n(samples, windowSize, sorted);
        std::sort(sorted, sorted + windowSize);
        median = sorted[windowSize / 2];
        const bool stable = sorted[windowSize - 1] - sorted[0] <= maxSpreadMm;
        confidence = stable ? std::min(confidence + 1, 5) : std::max(0, confidence - 2);
        return stable && confidence >= 2;
    }
};

struct Alignment {
    int vote = 0;
    int differenceMm = 0;
    bool large = false;
    bool uncertain = true;
    const char* evidence = "side readings uncertain";
};

Alignment assessAlignment(const DistanceFilter& left, bool leftReady,
                          const DistanceFilter& right, bool rightReady,
                          const DistanceFilter& center, bool centerReady) {
    // Range gates associate readings with the target region. They allow for different ridges
    // and use the raw reference plane of the center sensor only for this loose comparison.
    const auto nearTarget = [&](const DistanceFilter& side) {
        return centerReady ? std::abs(side.median - center.median) <= sideTargetToleranceMm :
                             side.median <= recoverySideRangeMm;
    };
    const bool leftTarget = leftReady && nearTarget(left);
    const bool rightTarget = rightReady && nearTarget(right);

    if (leftReady && rightReady && (leftTarget || rightTarget)) {
        const int difference = right.median - left.median;
        const int magnitude = std::abs(difference);
        if (magnitude <= alignmentDeadbandMm) return {0, difference, false, false, "within deadband"};

        const bool leftCloser = difference > 0;
        if (leftCloser ? leftTarget : rightTarget) {
            return {sideVoteSign * (leftCloser ? -1 : 1), difference,
                    magnitude >= largeMisalignmentMm, false, "stable side difference"};
        }
        return {};
    }

    if (leftTarget && right.misses >= missingSideSamples) {
        return {-sideVoteSign, 0, true, false, "left target, right beam clear"};
    }
    if (rightTarget && left.misses >= missingSideSamples) {
        return {sideVoteSign, 0, true, false, "right target, left beam clear"};
    }
    // A narrow stack can be centered between both side beams.
    if (centerReady && left.misses >= missingSideSamples && right.misses >= missingSideSamples) {
        return {0, 0, false, false, "center target, both side beams clear"};
    }
    return {};
}

bool pickupCancelled() {
    return controller.get_digital(pros::E_CONTROLLER_DIGITAL_X) != 0;
}

bool waitForPickupStep(std::uint32_t durationMs) {
    const auto start = pros::millis();
    while (pros::millis() - start < durationMs) {
        if (pickupCancelled()) return false;
        pros::delay(sampleMs);
    }
    return !pickupCancelled();
}
} // namespace smartStack
} // namespace

void testSmartStackPickup() {
    using namespace smartStack;

    const auto stopDrive = [] { chassis.tank(0, 0, true); };
    Mode mode = Mode::Recovery;
    const auto transition = [&](Mode next, const char* reason) {
        if (mode == next) return;
        std::printf("Smart stack %s -> %s: %s\n", modeName(mode), modeName(next), reason);
        mode = next;
    };
    const auto fail = [&](const char* reason) {
        stopDrive();
        lift.stop();
        transition(Mode::Failed, reason);
    };

    // Do not compete with a motion already running on the chassis.
    if (chassis.isInMotion()) {
        chassis.cancelAllMotions();
        fail("chassis motion was already active");
        return;
    }
    stopDrive();
    const double approachHeading = imu.get_rotation();
    if (!std::isfinite(approachHeading) || approachHeading == PROS_ERR_F) {
        fail("IMU unavailable");
        return;
    }
    std::printf("Smart stack %s: acquiring initial confidence\n", modeName(mode));

    DistanceFilter left, center, right;
    double targetHeading = approachHeading;
    int pendingVote = 0;
    bool pendingLarge = false;
    bool pendingRecovery = true;
    int voteSamples = 0;
    int lastCorrection = 0;
    int steering = 0;
    int speedLimit = maxForward;
    int closeSamples = 0;
    bool finalApproach = false;
    bool largeCorrection = false;
    const auto start = pros::millis();
    auto lastTelemetry = start - telemetryMs;
    auto lastCorrectionTime = start - settleMs;

    while (pros::millis() - start < approachTimeoutMs) {
        if (pickupCancelled()) {
            fail("X cancelled approach");
            return;
        }
        const auto now = pros::millis();
        const bool leftReady = left.read(leftClawDistance, maxSideMm, maxSideSpreadMm);
        const bool centerReady = center.read(distanceSensor, maxCenterMm, maxCenterSpreadMm);
        const bool rightReady = right.read(rightClawDistance, maxSideMm, maxSideSpreadMm);
        const int centerMm = center.median > 0 ? std::max(0, center.median - centerOffsetMm) : 0;
        const double heading = imu.get_rotation();
        if (!std::isfinite(heading) || heading == PROS_ERR_F) {
            fail("IMU lost");
            return;
        }
        if (pickupCancelled()) {
            fail("X cancelled approach");
            return;
        }
        if (pros::millis() - start >= approachTimeoutMs) break;

        const auto alignment = assessAlignment(left, leftReady, right, rightReady, center, centerReady);
        const bool closeReading = center.raw > 0 && center.raw - centerOffsetMm <= pickupDistanceMm;
        const bool atPickup = centerReady && closeReading && centerMm <= pickupDistanceMm;
        closeSamples = atPickup ? closeSamples + 1 : 0;
        const bool correctionSettling = now - lastCorrectionTime < settleMs;
        if (centerReady && !finalApproach && centerMm <= finalApproachMm &&
            !alignment.uncertain && !alignment.large &&
            !(mode == Mode::Correction && correctionSettling)) {
            finalApproach = true;
            targetHeading = heading;
        }

        int forward = 0;
        int turnLimit = 0;
        const bool recovering = !centerReady || (!finalApproach && alignment.uncertain);
        const bool guideRecovery = !centerReady && !finalApproach && alignment.vote != 0;
        const int vote = !closeReading && !finalApproach && (!recovering || guideRecovery) ?
                         alignment.vote : 0;
        if (vote == 0 || vote != pendingVote || alignment.large != pendingLarge ||
            recovering != pendingRecovery) {
            voteSamples = 0;
        }
        if (vote != 0) ++voteSamples;
        pendingVote = vote;
        pendingLarge = alignment.large;
        pendingRecovery = recovering;

        int votesNeeded = alignment.large || guideRecovery ? largeVoteSamples : smallVoteSamples;
        if (lastCorrection != 0 && vote == -lastCorrection) votesNeeded = reversalSamples;
        const bool confirmed = voteSamples >= votesNeeded;
        if (confirmed && !correctionSettling) {
            const double step = guideRecovery ? recoveryHeadingStepDeg :
                                alignment.large ? largeHeadingStepDeg : smallHeadingStepDeg;
            targetHeading = std::clamp(heading + vote * step,
                                       approachHeading - maxHeadingOffsetDeg,
                                       approachHeading + maxHeadingOffsetDeg);
            lastCorrection = vote;
            lastCorrectionTime = now;
            largeCorrection = alignment.large;
            voteSamples = 0;
            std::printf("Smart stack correction: %s vote=%+d step=%.1f imu=%.1f target=%.1f\n",
                        alignment.evidence, vote, step, heading, targetHeading);
        }

        if (closeReading) {
            // Pause as soon as a close reading arrives. Pickup needs a stable window
            // and consecutive close samples, including the latest raw reading.
            transition(centerReady ? Mode::FinalApproach : Mode::Recovery,
                       centerReady ? "checking pickup distance" : "close reading needs confirmation");
        } else if (recovering) {
            transition(Mode::Recovery, centerReady ? alignment.evidence : "center target unreliable");
            // No forward motion during recovery. A confirmed side vote may turn
            // toward the stack while the center beam is missing.
            if (guideRecovery && vote == lastCorrection && now - lastCorrectionTime < settleMs) {
                turnLimit = recoveryMaxSteering;
            } else {
                targetHeading = heading;
            }
        } else {
            int stagePower = farPower;
            if (centerMm <= mediumDistanceMm) stagePower = mediumPower;
            if (centerMm <= closeDistanceMm) stagePower = closePower;
            speedLimit = std::min(speedLimit, stagePower);
            forward = speedLimit;
            turnLimit = normalMaxSteering;

            if (finalApproach) {
                transition(Mode::FinalApproach, "center inside final approach range");
                forward = std::min(forward, finalPower);
                turnLimit = finalMaxSteering;
            } else if (now - lastCorrectionTime < settleMs) {
                transition(Mode::Correction, largeCorrection ? "confirmed large offset" : "confirmed small offset");
                if (largeCorrection) {
                    forward = std::min(forward, correctionPower);
                    turnLimit = std::min(correctionMaxSteering, forward);
                }
            } else {
                transition(Mode::NormalApproach, "holding heading between confirmed corrections");
            }
        }

        if (forward == 0 && turnLimit == 0) {
            steering = 0;
            stopDrive();
        } else {
            const double error = targetHeading - heading;
            double gain = headingGain;
            if (mode == Mode::FinalApproach) gain *= finalSteeringScale;
            if (mode == Mode::NormalApproach || mode == Mode::Correction) gain *= approachSteeringScale;
            const int requested = std::abs(error) <= headingDeadbandDeg ? 0 :
                static_cast<int>(std::lround(std::clamp(error * gain, -double(turnLimit), double(turnLimit))));
            steering = std::clamp(steering + std::clamp(requested - steering, -steeringStep, steeringStep),
                                  -turnLimit, turnLimit);
            // Reserve room for the full steering differential at maximum forward power.
            forward = std::min(forward, maxForward - std::abs(steering));
            // More left forward power turns clockwise, positive on the PROS IMU.
            chassis.tank(forward + steering, forward - steering, true);
        }

        if (now - lastTelemetry >= telemetryMs || closeSamples >= pickupSamples) {
            lastTelemetry = now;
            std::printf("Smart stack %s L=%d/%d C=%d/%d R=%d/%d confidence=%d/%d/%d "
                        "error=%+dmm vote=%+d large=%d turn=%+d fwd=%d imu=%.1f target=%.1f evidence=%s\n",
                        modeName(mode), left.raw, left.median, center.raw, centerMm, right.raw, right.median,
                        left.confidence, center.confidence, right.confidence, alignment.differenceMm,
                        vote, alignment.large, steering, forward, heading, targetHeading, alignment.evidence);
        }
        if (closeSamples >= pickupSamples) {
            stopDrive();
            if (pickupCancelled()) {
                fail("X cancelled before pickup");
                return;
            }
            if (!enableAutomaticPickup) {
                transition(Mode::Complete, "pickup distance confirmed, automatic pickup disabled");
                return;
            }
            transition(Mode::Pickup, "pickup distance confirmed");
            claw.close();
            if (!waitForPickupStep(clawCloseMs)) {
                fail("X cancelled during claw closure");
                return;
            }
            lift.manual(liftPower);
            if (!waitForPickupStep(liftRaiseMs)) {
                fail("X cancelled while raising lift");
                return;
            }
            lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
            lift.stop();
            transition(Mode::Complete, "lift raise complete");
            return;
        }
        pros::delay(sampleMs);
    }

    fail("maximum approach time exceeded");
}

namespace pdStackPickup {
bool runScenarioTests();
void run(pros::Distance& leftSensor, pros::Distance& rightSensor);
}

void testPDStackPickup() {
    if (!pdStackPickup::runScenarioTests()) {
        std::printf("Stack simulator failed; robot approach was not started\n");
        return;
    }
    pdStackPickup::run(leftClawDistance, rightClawDistance);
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

namespace {
// JEET2 approaches the stack using the heading and center reading from the search.
bool driveToStackJeet2(int lastCenterMm, double targetHeading) {
    constexpr int sideMatchToleranceMm = 90;
    constexpr int approachEndMm = 155;
    constexpr int approachPower = 28;
    // constexpr int sideTurnPower = 12; // Used by lost-target steering.
    constexpr double maxHeadingDeviation = 5.0;
    constexpr double headingGain = 4.0;
    constexpr double maxTurn = 16.0;
    constexpr std::uint32_t approachTimeoutMs = 4000;

    if (!std::isfinite(targetHeading)) return false;

    const auto approachStart = pros::millis();
    while (pros::millis() - approachStart < approachTimeoutMs &&
           !controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
        const int center = distanceSensor.get();
        const double heading = imu.get_heading();
        if (center == PROS_ERR || !std::isfinite(heading)) break;

        // Reject a distant background reading when the center beam loses the stack.
        const bool centerSeesStack = center > 0 && center <= stackSearchMaxMm &&
            (lastCenterMm == 0 || center <= lastCenterMm + sideMatchToleranceMm);
        const double headingOffset = std::remainder(heading - targetHeading, 360.0);
        int throttle = 0;
        double turn = 0;

        if (centerSeesStack) {
            lastCenterMm = center;
            if (center <= approachEndMm) {
                chassis.arcade(0, 0, true);
                return true;
            }

            throttle = approachPower;
            turn = std::clamp(-headingGain * headingOffset, -maxTurn, maxTurn);
        }

        /*
        Lost-target steering is disabled for this test.
        else if (lastCenterMm > 0) {
            const int left = leftClawDistance.get();
            const int right = rightClawDistance.get();
            if (left == PROS_ERR || right == PROS_ERR) break;

            // Use the last center distance to tell the stack from other objects.
            const bool leftSeesStack = left > 0 && std::abs(left - lastCenterMm) <= sideMatchToleranceMm;
            const bool rightSeesStack = right > 0 && std::abs(right - lastCenterMm) <= sideMatchToleranceMm;
            if (leftSeesStack != rightSeesStack) {
                turn = rightSeesStack ? -sideTurnPower : sideTurnPower;
            }
        }
        */

        // Reduce steering near the heading limit and allow only inward steering beyond it.
        turn = std::clamp(turn,
                          -headingGain * std::max(0.0, maxHeadingDeviation + headingOffset),
                           headingGain * std::max(0.0, maxHeadingDeviation - headingOffset));
        if (std::abs(headingOffset) >= maxHeadingDeviation) throttle = 0;
        chassis.arcade(throttle, static_cast<int>(std::round(turn)), true);
        pros::delay(10);
    }

    // Stop on cancellation, timeout, or a sensor error.
    chassis.arcade(0, 0, true);
    return false;

    /*
    The previous slowdown, clearance, and pickup logic is disabled for this test.
    Restore these settings and checks when re-enabling the full pickup.
    constexpr int sideClearanceMm = 500;
    constexpr int slowDistanceMm = 200;
    constexpr int clearanceCheckMm = 100;
    constexpr int grabDistanceMm = 50;
    constexpr int slowPower = 15;
    constexpr int creepPower = 10;
    bool slowApproach = false;
    bool checkingClearance = false;

    When the center sensor sees the stack:
            if (center <= slowDistanceMm) slowApproach = true;
            if (center <= clearanceCheckMm) checkingClearance = true;

            const bool leftClear = left >= center + sideClearanceMm;
            const bool rightClear = right >= center + sideClearanceMm;

            if (checkingClearance && (!leftClear || !rightClear)) {
                // Pause forward motion and steer away from the occupied side.
                if (leftClear != rightClear) turn = leftClear ? -sideTurnPower : sideTurnPower;
            } else if (center <= grabDistanceMm) {
                chassis.arcade(0, 0, true);
                claw.close();
                return true;
            } else {
                throttle = checkingClearance ? creepPower : (slowApproach ? slowPower : approachPower);
                turn = std::clamp(-headingGain * headingOffset, -maxTurn, maxTurn);
            }
    */
}
} // namespace

bool driveToStack() {
    return driveToStackJeet2(0, imu.get_heading());
}

namespace {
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

    // A side sensor sees the stack when it reports a positive reading up to 250 mm.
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

    // Finish the right-side check before starting the left-side check.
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
} // namespace

namespace {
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
} // namespace

void testing_ds() {
    int centerMm = 0;
    double targetHeading = 0;
    // if (findStackByTurning(StackSearchDirection::Right, centerMm, targetHeading)) {
    //     claw.open();
    //     if (driveToStackJeet2(centerMm, targetHeading)) {
    //         adjustement();
    //     }
    // }
    //findStackByTurning(StackSearchDirection::Right, centerMm, targetHeading);
    adjustement();
}

void threeStack() {
    chassis.setPose(0, 0, 0);

    // chassis.tank(-55, -10, true);
    // pros::delay(400);
    // chassis.tank(0, 0, true);
    // Toggle
    rotateSideToggleToAlliance();
    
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
        const int rightMm = sideDistanceSensor.get();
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
    rotateSideToggleToAlliance();
    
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
    rotateSideToggleToAlliance();
    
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

