#pragma once

#include "main.h"

#include <cstdint>
#include <optional>

class Wrist;

class Lift {
private:
    pros::MotorGroup liftMotors;
    pros::Motor leftMotor;
    pros::Motor rightMotor;
    bool homed = false;
    enum class LoweringState { Idle, Moving, Stalled };
    LoweringState loweringState = LoweringState::Idle;
    std::int32_t leftAnchor = 0;
    std::int32_t rightAnchor = 0;
    std::uint32_t loweringStartedAt = 0;
    std::uint32_t stationarySince = 0;
    std::uint32_t loweringTimeoutMs = 0;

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

    // Homes once by lowering to the bottom stop, then tares both encoders.
    bool homeIfNeeded();
    std::optional<PositionDegrees> getPositionDegrees() const;

    // Blocking, timed fold sequence. Does not read or zero any sensor.
    void foldInSize(Wrist& wrist);

    // Raises for raiseMs (300 ms by default), then commands the wrist up.
    // Does not home or zero any sensor, or verify wrist movement.
    bool unfold(Wrist& wrist, int raiseMs = 300);
};
