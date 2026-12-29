#include "lift.hpp"
#include "wrist.hpp"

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
    : liftMotors({leftPort, rightPort}, pros::MotorGearset::blue),
      leftMotor(leftPort), rightMotor(rightPort) {
    liftMotors.set_brake_mode_all(pros::MotorBrake::coast);
}


// =====================================================
// STOP
// =====================================================

const pros::MotorGroup& Lift::getMotorGroup() const {
    return liftMotors;
}

void Lift::stop() {
    loweringState = LoweringState::Idle;
    positionMove = PositionMoveStatus::Idle;
    liftMotors.brake();
}


// =====================================================
// MANUAL CONTROL
// =====================================================

bool Lift::manual(double speed) {
    loweringState = LoweringState::Idle;
    positionMove = PositionMoveStatus::Idle;
    return liftMotors.move(speed) == 1;
}

bool Lift::isStationary() const {
    constexpr double stationaryToleranceRpm = 3.0;
    return std::fabs(leftMotor.get_actual_velocity()) <= stationaryToleranceRpm &&
           std::fabs(rightMotor.get_actual_velocity()) <= stationaryToleranceRpm;
}


void Lift::startLoweringUntilStopped(int timeoutMs, int loweringPower) {
    if (timeoutMs <= 0) {
        stop();
        return;
    }

    // Raw counts avoid depending on the configured encoder units.
    auto encoderTimestamp = pros::millis();
    leftAnchor = leftMotor.get_raw_position(&encoderTimestamp);
    rightAnchor = rightMotor.get_raw_position(&encoderTimestamp);
    if (leftAnchor == PROS_ERR || rightAnchor == PROS_ERR) {
        stop();
        return;
    }

    if (!manual(-std::clamp(loweringPower, 0, 127))) {
        stop();
        return;
    }
    loweringStartedAt = pros::millis();
    stationarySince = loweringStartedAt;
    loweringTimeoutMs = static_cast<std::uint32_t>(timeoutMs);
    loweringState = LoweringState::Moving;
}

bool Lift::isLowering() const {
    return loweringState == LoweringState::Moving;
}

void Lift::updateLoweringUntilStopped() {
    if (!isLowering()) return;

    constexpr std::uint32_t startupMs = 30;
    constexpr std::uint32_t stallMs = 40;
    constexpr int movementCounts = 2;

    const auto now = pros::millis();
    if (now - loweringStartedAt >= loweringTimeoutMs) {
        stop();
        return;
    }

    auto encoderTimestamp = now;
    const auto left = leftMotor.get_raw_position(&encoderTimestamp);
    const auto right = rightMotor.get_raw_position(&encoderTimestamp);
    if (left == PROS_ERR || right == PROS_ERR) {
        stop();
        return;
    }

    // Compare against fixed anchors so slow accumulated movement also counts.
    if (now - loweringStartedAt < startupMs ||
        std::fabs(static_cast<double>(left) - leftAnchor) > movementCounts ||
        std::fabs(static_cast<double>(right) - rightAnchor) > movementCounts) {
        leftAnchor = left;
        rightAnchor = right;
        stationarySince = now;
    } else if (now - stationarySince >= stallMs) {
        stop();
        loweringState = LoweringState::Stalled;
    }
}

bool Lift::lowerUntilStopped(int timeoutMs, int loweringPower) {
    startLoweringUntilStopped(timeoutMs, loweringPower);
    while (isLowering()) {
        pros::delay(10);
        updateLoweringUntilStopped();
    }
    return loweringState == LoweringState::Stalled;
}

bool Lift::homeIfNeeded() {
    return homed || home();
}

bool Lift::home() {
    if (pros::competition::is_disabled()) return false;
    homed = false;

    if (leftMotor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES) != 1 ||
        rightMotor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES) != 1) return false;

    if (!lowerUntilStopped(2000, 127) || pros::competition::is_disabled()) return false;

    const auto leftTared = leftMotor.tare_position();
    const auto rightTared = rightMotor.tare_position();
    homed = leftTared == 1 && rightTared == 1;
    return homed;
}

std::optional<Lift::PositionDegrees> Lift::getPositionDegrees() const {
    if (!homed) return std::nullopt;

    const auto left = leftMotor.get_position();
    const auto right = rightMotor.get_position();
    if (!std::isfinite(left) || !std::isfinite(right)) return std::nullopt;

    return PositionDegrees{left, right};
}

bool Lift::startPositionMove(double targetDegrees) {
    constexpr int speedRpm = 550;
    if (!std::isfinite(targetDegrees) || targetDegrees < 0 ||
        pros::competition::is_disabled() || !getPositionDegrees() ||
        leftMotor.move_absolute(targetDegrees, speedRpm) != 1 ||
        rightMotor.move_absolute(targetDegrees, speedRpm) != 1) {
        stop();
        positionMove = PositionMoveStatus::Failed;
        return false;
    }

    loweringState = LoweringState::Idle;
    positionTargetDegrees = targetDegrees;
    positionMoveStartedAt = pros::millis();
    positionMove = PositionMoveStatus::Moving;
    return true;
}

Lift::PositionMoveStatus Lift::updatePositionMove() {
    if (positionMove != PositionMoveStatus::Moving) return positionMove;

    constexpr double toleranceDegrees = 5;
    constexpr std::uint32_t startupMs = 400;
    constexpr std::uint32_t timeoutMs = 2500;
    const auto elapsed = pros::millis() - positionMoveStartedAt;
    const auto position = getPositionDegrees();
    auto result = PositionMoveStatus::Failed;

    if (position && elapsed < timeoutMs && !pros::competition::is_disabled()) {
        if (!isStationary()) return PositionMoveStatus::Moving;

        const bool atTarget = std::abs(position->left - positionTargetDegrees) <= toleranceDegrees &&
                              std::abs(position->right - positionTargetDegrees) <= toleranceDegrees;
        if (atTarget) {
            result = PositionMoveStatus::Reached;
        } else if (elapsed < startupMs) {
            return PositionMoveStatus::Moving;
        }
    }

    stop();
    positionMove = result;
    return positionMove;
}

Lift::PositionMoveStatus Lift::positionMoveStatus() const {
    return positionMove;
}
