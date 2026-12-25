#include "autons.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>

namespace pdStackPickup {
namespace {
constexpr int approachPower = 90;
constexpr int correctionPower = 40;//25
constexpr int searchTurnPower = 25;
constexpr int sideAlignmentDeadbandMm = 35;
constexpr int centerOffsetMm = 5;
constexpr int pickupDistanceMm = 50;
constexpr int pickupSamples = 3;
constexpr int maxCenterMm = 800;
constexpr int maxSideMm = 950;
constexpr int sideTargetToleranceMm = 200;
constexpr int sideAcquisitionRangeMm = 650;
constexpr std::uint32_t loopMs = 5;
constexpr std::uint32_t clawCloseMs = 275;
constexpr std::uint32_t liftRaiseMs = 300;
constexpr std::uint32_t approachTimeoutMs = 6000;

struct DriveCommand {
    int forward;
    int turn;
};

bool cancelled() {
    return controller.get_digital(pros::E_CONTROLLER_DIGITAL_X) != 0;
}

bool waitForPickup(std::uint32_t durationMs) {
    const auto start = pros::millis();
    while (pros::millis() - start < durationMs) {
        if (cancelled()) return false;
        pros::delay(loopMs);
    }
    return !cancelled();
}

bool validDistance(int distanceMm) {
    return distanceMm != PROS_ERR && distanceMm > 0;
}

bool seesSideTarget(int sideMm, bool centerSees, int centerMm) {
    if (!validDistance(sideMm) || sideMm > maxSideMm) return false;
    if (centerSees) return std::abs(sideMm - centerMm) <= sideTargetToleranceMm;
    return sideMm <= sideAcquisitionRangeMm;
}

DriveCommand chooseDriveCommand(bool leftSees, bool centerSees, bool rightSees,
                                int leftMm, int rightMm, bool atPickupDistance = false) {
    if (atPickupDistance) return {0, 0};

    if (centerSees) {
        if (leftSees && rightSees) {
            if (leftMm + sideAlignmentDeadbandMm  < rightMm) {
                return {approachPower, -correctionPower};
            }
            if (rightMm + sideAlignmentDeadbandMm < leftMm) {
                return {approachPower, correctionPower};
            }
            return {approachPower, 0};
        }
        if (leftSees) return {approachPower, -correctionPower};
        if (rightSees) return {approachPower, correctionPower};
        return {approachPower, 0};
    }

    if (leftSees && rightSees) {
        if (leftMm + sideAlignmentDeadbandMm < rightMm) {
            return {0, -searchTurnPower};
        }
        if (rightMm + sideAlignmentDeadbandMm < leftMm) {
            return {0, searchTurnPower};
        }
        return {0, 0};
    }
    if (leftSees) return {0, -searchTurnPower};
    if (rightSees) return {0, searchTurnPower};
    return {0, 0};
}

bool centerAtPickupDistance(bool centerSees, int centerMm) {
    return centerSees && centerMm <= pickupDistanceMm;
}

bool pickupCandidate(bool centerSees, int centerMm, bool leftSees, bool rightSees) {
    return centerAtPickupDistance(centerSees, centerMm) && !leftSees && !rightSees;
}

bool updatePickupConfirmation(bool candidate, int& consecutiveSamples) {
    consecutiveSamples = candidate ? consecutiveSamples + 1 : 0;
    return consecutiveSamples >= pickupSamples;
}

bool sameCommand(DriveCommand actual, DriveCommand expected) {
    return actual.forward == expected.forward && actual.turn == expected.turn;
}

} // namespace

bool runScenarioTests() {
    struct Scenario {
        const char* name;
        bool leftSees;
        bool centerSees;
        bool rightSees;
        int leftMm;
        int rightMm;
        DriveCommand expected;
    };

    const Scenario scenarios[] = {
        {"no sensors see stack", false, false, false, 0, 0, {0, 0}},
        {"left only", true, false, false, 300, 0, {0, -searchTurnPower}},
        {"center only", false, true, false, 0, 0, {approachPower, 0}},
        {"right only", false, false, true, 0, 300, {0, searchTurnPower}},
        {"left and center", true, true, false, 300, 0, {approachPower, -correctionPower}},
        {"left and right, left closer", true, false, true, 250, 400, {0, -searchTurnPower}},
        {"center and right", false, true, true, 0, 300, {approachPower, correctionPower}},
        {"all three, left closer", true, true, true, 250, 400, {approachPower, -correctionPower}}
    };

    bool passed = true;
    for (const Scenario& scenario : scenarios) {
        const DriveCommand actual = chooseDriveCommand(
            scenario.leftSees, scenario.centerSees, scenario.rightSees,
            scenario.leftMm, scenario.rightMm);
        const bool scenarioPassed = sameCommand(actual, scenario.expected);
        std::printf("Stack simulator %s: %s\n", scenario.name, scenarioPassed ? "PASS" : "FAIL");
        if (!scenarioPassed) passed = false;
    }
    if (!sameCommand(chooseDriveCommand(true, true, false, 20, 0, true), {0, 0})) passed = false;
    if (!sameCommand(chooseDriveCommand(false, true, true, 0, 20, true), {0, 0})) passed = false;

    int closeSamples = 0;
    if (updatePickupConfirmation(
            pickupCandidate(true, 20, false, false), closeSamples)) passed = false;
    if (updatePickupConfirmation(
            pickupCandidate(true, 20, false, false), closeSamples)) passed = false;
    if (updatePickupConfirmation(
            pickupCandidate(true, 20, true, false), closeSamples)) passed = false;
    if (closeSamples != 0) passed = false;
    if (updatePickupConfirmation(
            pickupCandidate(true, 20, false, false), closeSamples)) passed = false;
    if (updatePickupConfirmation(
            pickupCandidate(true, 20, false, false), closeSamples)) passed = false;
    if (!updatePickupConfirmation(
            pickupCandidate(true, 20, false, false), closeSamples)) passed = false;
    if (!centerAtPickupDistance(true, 20)) passed = false;
    if (centerAtPickupDistance(true, pickupDistanceMm + 1)) passed = false;
    if (centerAtPickupDistance(false, 20)) passed = false;
    if (pickupCandidate(true, 20, false, true)) passed = false;
    if (pickupCandidate(true, 20, true, false)) passed = false;
    if (pickupCandidate(false, 20, false, false)) passed = false;

    std::printf("Stack simulator pickup confirmation: %s\n", passed ? "PASS" : "FAIL");
    return passed;
}

void run(pros::Distance& leftSensor, pros::Distance& rightSensor) {
    const auto stopDrive = [] { chassis.tank(0, 0, true); };
    const auto fail = [&](const char* reason) {
        stopDrive();
        lift.stop();
        std::printf("Stack pickup stopped: %s\n", reason);
    };

    if (chassis.isInMotion()) {
        chassis.cancelAllMotions();
        fail("another chassis motion was active");
        return;
    }

    stopDrive();
    const auto start = pros::millis();
    int closeSamples = 0;

    while (pros::millis() - start < approachTimeoutMs) {
        if (cancelled()) {
            fail("X cancelled approach");
            return;
        }

        const int leftMm = leftSensor.get();
        const int centerRawMm = distanceSensor.get();
        const int rightMm = rightSensor.get();
        const bool centerSees = validDistance(centerRawMm) &&
                                centerRawMm <= maxCenterMm + centerOffsetMm;
        const int centerMm = centerSees ? (centerRawMm > 999 ? 0 : centerRawMm):0;
        const bool leftSees = seesSideTarget(leftMm, centerSees, centerRawMm);
        const bool rightSees = seesSideTarget(rightMm, centerSees, centerRawMm);

        const bool atPickupDistance = centerAtPickupDistance(centerSees, centerMm);
        if (updatePickupConfirmation(
                pickupCandidate(centerSees, centerMm, leftSees, rightSees), closeSamples)) 
        {
            stopDrive();
            if (cancelled()) {
                fail("X cancelled before pickup");
                return;
            }

            std::printf("Stack pickup: center close and both side sensors clear\n");
            claw.close();
            if (!waitForPickup(clawCloseMs)) {
                fail("X cancelled while closing claw");
                return;
            }

            lift.manual(127);
            if (!waitForPickup(liftRaiseMs)) {
                fail("X cancelled while raising lift");
                return;
            }
            lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
            lift.stop();
            std::printf("Stack pickup complete\n");
            return;
        }

        if (cancelled()) {
            fail("X cancelled approach");
            return;
        }

        const DriveCommand command = chooseDriveCommand(
            leftSees, centerSees, rightSees, leftMm, rightMm, atPickupDistance);
        chassis.tank(command.forward + command.turn,
                      command.forward - command.turn, true);
        pros::delay(loopMs);
    }

    fail("approach timed out");
}
} // namespace pdStackPickup
