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
    // Raise for clearance without relying on an uncalibrated rotation sensor.
    if (raiseMs <= 0) {
        stop();
        return false;
    }

    manual(100);
    pros::delay(raiseMs);
    stop();

    wrist.moveUP();
    return true;

    // // Like reset(), seek the bottom using motor movement, with a timeout.
    // // Keep reset() unchanged; this sequence also tares both motor encoders
    // // and does not zero anything if homing times out.
    // double lastLeft = liftMotors.get_position(0);
    // double lastRight = liftMotors.get_position(1);
    // int stableMs = 0;
    // manual(-100);
    // for (int elapsed = 0; elapsed < 3000 && stableMs < 500; elapsed += 20) {
    //     pros::delay(20);
    //     const double left = liftMotors.get_position(0);
    //     const double right = liftMotors.get_position(1);
    //     // Allow initial motor response, and require both motors to stop.
    //     if (elapsed >= 300 && std::isfinite(left) && std::isfinite(right) &&
    //         std::fabs(left - lastLeft) < 0.5 &&
    //         std::fabs(right - lastRight) < 0.5) {
    //         stableMs += 20;
    //     } else {
    //         stableMs = 0;
    //     }
    //     lastLeft = left;
    //     lastRight = right;
    // }
    // stop();

    // if (stableMs < 500) return false;

    // liftMotors.tare_position_all();
    // rotationSensor.reset_position();
    // targetAngle = 0.0;
    // return true;
}


// =====================================================
// CONSTRUCTOR
// =====================================================

Lift::Lift(
    signed char leftPort,
    signed char rightPort,
    signed char rotationPort
)
    : liftMotors({leftPort, rightPort}, pros::MotorGearset::red),
      leftMotorPort(std::abs(static_cast<int>(leftPort))),
      rightMotorPort(std::abs(static_cast<int>(rightPort))),
      rotationSensor(rotationPort) {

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

    // Manual control cancels automatic movement
    autoMode = false;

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

// =====================================================
// GET ANGLE
// =====================================================

double Lift::getAngle() {

    return rotationSensor.get_position() / 100.0;
}


// =====================================================
// MOVE TO ANGLE
// =====================================================

void Lift::moveAngle(double angle) {

    targetAngle = angle;
    matchloadPreset = false;
    angleSettling = false;
    angleMoveStart = pros::millis();
    autoMode = true;
}

void Lift::moveToMatchloadHeight(double angle) {
    liftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    moveAngle(angle);
    matchloadPreset = true;
}


// =====================================================
// CHECK IF AUTO MODE IS ACTIVE
// =====================================================

bool Lift::isAuto() {

    return autoMode;
}


// =====================================================
// CHECK TARGET
// =====================================================

bool Lift::atTarget() {
   
    return std::abs(
        targetAngle - getAngle()
    ) <= margin;
}


// =====================================================
// AUTOMATIC UPDATE
// =====================================================

void Lift::update() {

    // Do nothing if automatic movement is not active
    if (!autoMode) {
        return;
    }


    const auto now = pros::millis();
    const auto sensorPosition = rotationSensor.get_position();
    if (sensorPosition == PROS_ERR ||
        (matchloadPreset && now - angleMoveStart >= 3000)) {
        cancelAuto();
        return;
    }

    double currentAngle = sensorPosition / 100.0;

    double error =
        targetAngle - currentAngle;


    // Brake inside the target window, but keep checking for preset overshoot.
    const double tolerance = matchloadPreset ? 0.35 : margin;
    if (std::abs(error) <= tolerance) {

        stop();

        if (!matchloadPreset) {
            autoMode = false;
        } else {
            if (!angleSettling) {
                angleSettling = true;
                angleSettledSince = now;
            }
            if (now - angleSettledSince >= 150) autoMode = false;
        }

        return;
    }
    angleSettling = false;

    // Gentler matchload positioning; existing pickup gains remain unchanged.
    if (matchloadPreset) {
        const double power = error > 0
            ? std::clamp(kpUp * error, 20.0, 50.0)
            : std::clamp(kpDown * error, -30.0, -10.0);
        liftMotors.move(power);
        return;
    }


    // Proportional control with a minimum output to overcome static friction/load.
    double speed = (error > 0 ? kpUp : kpDown) * error; //double speed = kp * error;


    // This point is reached only when outside the target margin, so preserve
    // the direction while ensuring small errors still produce useful movement.
    if (speed > 0) {
        speed = std::max(speed, minUpOutput);
    } else {
        speed = std::min(speed, -minDownOutput);
    }

    // Limit motor power
    speed = std::clamp(
        speed,
        -90.0,
        127.0
    );


    liftMotors.move(speed);
}


// =====================================================
// CANCEL AUTOMATIC MOVEMENT
// =====================================================

void Lift::cancelAuto() {

    autoMode = false;

    stop();
}


// =====================================================
// RESET LIFT
// =====================================================

void Lift::reset() {

    // Temporarily coast while moving into hard stop
    liftMotors.set_brake_mode_all(
        pros::E_MOTOR_BRAKE_COAST
    );


    // Move downward into physical hard stop
    liftMotors.move(-80);


    int stableTime = 0;
    int totalTime = 0;


    double lastPosition =
        (
            liftMotors.get_position(0)
            +
            liftMotors.get_position(1)
        ) / 2.0;


    // Wait until lift stops physically moving
    while (
        stableTime < 500
        &&
        totalTime < 3000
    ) {

        pros::delay(20);

        totalTime += 20;


        double currentPosition =
            (
                liftMotors.get_position(0)
                +
                liftMotors.get_position(1)
            ) / 2.0;


        if (
            std::fabs(
                currentPosition - lastPosition
            ) < 0.5
        ) {

            stableTime += 20;
        }
        else {

            stableTime = 0;
        }


        lastPosition = currentPosition;
    }


    // Stop motors
    liftMotors.move(0);


    // Physical bottom becomes 0 degrees
    rotationSensor.reset_position();


    targetAngle = 0.0;

    autoMode = false;


    // Restore hold brake mode
    liftMotors.set_brake_mode_all(
        pros::E_MOTOR_BRAKE_HOLD
    );


    stop();
}
