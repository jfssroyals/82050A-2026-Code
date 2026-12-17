#include "lift.hpp"
#include "wrist.hpp"
#include "pros/motors.h"

#include <algorithm>
#include <cmath>

void Lift::foldInSize(Wrist& wrist) {
    // Starting values: tune on the robot for wrist clearance and starting size.
    constexpr int raiseMs = 800;
    constexpr int wristMs = 1000;
    constexpr int lowerMs = 100;

    manual(80);
    pros::delay(raiseMs);
    stop();

    wrist.moveDOWN();
    pros::delay(wristMs);

    manual(-60);
    pros::delay(lowerMs);
    stop();
}

bool Lift::unfold(Wrist& wrist, int raiseMs) {
    if (raiseMs <= 0) {
        stop();
        return false;
    }

    manual(100);
    pros::delay(raiseMs);
    stop();

    wrist.moveUP();
    return true;
}

Lift::Lift(signed char leftPort, signed char rightPort)
    : liftMotors({leftPort, rightPort}, pros::MotorGearset::red),
      leftMotorPort(std::abs(static_cast<int>(leftPort))),
      rightMotorPort(std::abs(static_cast<int>(rightPort))) {
    liftMotors.set_brake_mode_all(pros::MotorBrake::coast);
}


// =====================================================
// STOP
// =====================================================

const pros::MotorGroup& Lift::getMotorGroup() const {
    return liftMotors;
}

void Lift::stop() {

    liftMotors.brake();
}


// =====================================================
// MANUAL CONTROL
// =====================================================

void Lift::manual(double speed) {
    liftMotors.move(speed);
}


bool Lift::lowerUntilStopped(int timeoutMs, int loweringPower) {
    if (timeoutMs <= 0) {
        stop();
        return false;
    }

    constexpr int startupMs = 30;
    constexpr int stallMs = 40;
    constexpr int movementCounts = 2;

    // Raw counts avoid depending on the configured encoder units.
    auto leftAnchor = pros::c::motor_get_raw_position(leftMotorPort, nullptr);
    auto rightAnchor = pros::c::motor_get_raw_position(rightMotorPort, nullptr);
    if (leftAnchor == PROS_ERR || rightAnchor == PROS_ERR) {
        stop();
        return false;
    }

    manual(-std::clamp(loweringPower, 0, 127));
    const auto start = pros::millis();
    auto stationarySince = start;
    bool stalled = false;

    while (pros::millis() - start < static_cast<unsigned>(timeoutMs)) {
        pros::delay(10);
        const auto now = pros::millis();
        const auto left = pros::c::motor_get_raw_position(leftMotorPort, nullptr);
        const auto right = pros::c::motor_get_raw_position(rightMotorPort, nullptr);
        if (left == PROS_ERR || right == PROS_ERR) break;

        // Compare against fixed anchors so slow accumulated movement also counts.
        if (now - start < startupMs ||
            std::fabs(static_cast<double>(left) - leftAnchor) > movementCounts ||
            std::fabs(static_cast<double>(right) - rightAnchor) > movementCounts) {
            leftAnchor = left;
            rightAnchor = right;
            stationarySince = now;
        } else if (now - stationarySince >= stallMs) {
            stalled = true;
            break;
        }
    }

    stop();
    return stalled;
}
