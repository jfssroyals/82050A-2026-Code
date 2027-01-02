#pragma once

#include "main.h"

#include <cstdint>
#include <optional>

class Wrist;

class Lift {
public:
    enum class PositionMoveStatus { Idle, Moving, Reached, Failed };

private:
    pros::MotorGroup liftMotors;
    pros::Motor leftMotor;
    pros::Motor rightMotor;
    bool homed = false;
    bool homing = false;
    enum class LoweringState { Idle, Moving, Stalled };
    LoweringState loweringState = LoweringState::Idle;
    std::int32_t leftAnchor = 0;
    std::int32_t rightAnchor = 0;
    std::uint32_t loweringStartedAt = 0;
    std::uint32_t stationarySince = 0;
    std::uint32_t loweringTimeoutMs = 0;
    PositionMoveStatus positionMove = PositionMoveStatus::Idle;
    double positionTargetDegrees = 0;
    std::uint32_t positionMoveStartedAt = 0;

public:
    struct PositionDegrees {
        double left;
        double right;
    };

    Lift(signed char leftPort, signed char rightPort);

    // Motor control
    const pros::MotorGroup& getMotorGroup() const;
    void stop();
    bool manual(double speed);
    bool isStationary() const;
    // Non-blocking lowering. Call update regularly until isLowering() is false.
    void startLoweringUntilStopped(int timeoutMs, int loweringPower);
    void updateLoweringUntilStopped();
    bool isLowering() const;

    // Lowers until both motor encoders stop changing, then stops without bouncing up.
    // Blocking; returns true on stall detection, false on timeout/sensor error.
    bool lowerUntilStopped(int timeoutMs = 2000, int loweringPower = 80);

    // Lowers to the bottom stop and tares both encoders, even if already homed.
    bool home();
    // Non-blocking homing. Call updateHoming regularly while isHoming() is true.
    bool startHoming();
    void updateHoming();
    bool isHoming() const;
    // Skips homing if both encoders already have a home reference.
    bool homeIfNeeded();
    std::optional<PositionDegrees> getPositionDegrees() const;

    // Starts a move in motor encoder degrees from home. Poll while moving.
    bool startPositionMove(double targetDegrees);
    PositionMoveStatus updatePositionMove();
    PositionMoveStatus positionMoveStatus() const;

    // Blocking, timed fold sequence. Does not read or zero any sensor.
    void foldInSize(Wrist& wrist);

    // Raises for raiseMs (300 ms by default), then commands the wrist up.
    // Does not home or zero any sensor, or verify wrist movement.
    bool unfold(Wrist& wrist, int raiseMs = 300);
};
