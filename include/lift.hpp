#pragma once

#include "main.h"

class Wrist;

class Lift {
private:
    pros::MotorGroup liftMotors;
    unsigned char leftMotorPort;
    unsigned char rightMotorPort;

public:
    Lift(signed char leftPort, signed char rightPort);

    // Motor control
    const pros::MotorGroup& getMotorGroup() const;
    void stop();
    void manual(double speed);
    // Lowers until both motor encoders stop changing, then stops without bouncing up.
    // Blocking; returns true on stall detection, false on timeout/sensor error.
    bool lowerUntilStopped(int timeoutMs = 2000, int loweringPower = 80);

    // Blocking, timed fold sequence. Does not read or zero any sensor.
    void foldInSize(Wrist& wrist);

    // Raises for raiseMs (300 ms by default), then commands the wrist up.
    // Does not home or zero any sensor, or verify wrist movement.
    bool unfold(Wrist& wrist, int raiseMs = 300);
};
