#include "autons.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace pdStackPickup {
namespace {
constexpr bool enableAutomaticPickup = true;
constexpr int centerOffsetMm = 5;
constexpr int maxCenterMm = 800;
constexpr int maxSideMm = 950;
constexpr int centerSpreadMm = 65;
constexpr int sideSpreadMm = 70;
// A loose range gate rejects unrelated objects without requiring matching ridges.
constexpr int sideTargetToleranceMm = 200;
constexpr int medDistanceMm = 380;
constexpr int closeDistanceMm = 240;
constexpr int finalDistanceMm = 145;
constexpr int pickupDistanceMm = 25;
constexpr int pickupSamples = 3;
constexpr int maxForward = 127;
constexpr int farPower = 127;
constexpr int mediumPower = 90;
constexpr int closePower = 65;
constexpr int finalPower = 42;
constexpr int centerOnlyPower = 65;
constexpr double forwardRiseRate = 150.0; // Power units per second.
constexpr double alignmentSlowdownStartMm = 45.0;
constexpr double alignmentSlowdownFullMm = 170.0;
constexpr double maxAlignmentSlowdown = 0.45;

constexpr double kp = 0.12; // Power per mm.  0.095 before
constexpr double kd = 0.008; // Power per (mm/s).
constexpr double alignmentDeadbandMm = 30.0; //30
constexpr double maxErrorMm = 220.0;
constexpr double errorFilterSeconds = 0.12;
constexpr double derivativeFilterSeconds = 0.16;
constexpr double maxDerivativeMmPerSec = 450.0;
constexpr int steeringDirection = 1; // Flip only the PD contribution.
constexpr double maxSteering = 20.0; //16 //20
constexpr double finalMaxSteering = 5.0;
constexpr double finalPDScale = 0.30;
constexpr double steeringSlewRate = 75.0; // Power units per second.
constexpr double headingGain = 0.45;
constexpr double maxHeadingCorrection = 4.0;

constexpr int liftPower = 127;
constexpr std::uint32_t clawCloseMs = 275;
constexpr std::uint32_t liftRaiseMs = 300;
constexpr std::uint32_t loopMs = 20;
constexpr std::uint32_t maxDerivativeIntervalMs = 100;
constexpr std::uint32_t telemetryMs = 100;
constexpr std::uint32_t approachTimeoutMs = 6000;

enum class Mode { Normal, Correction, Recovery, Final, Pickup, Complete, Failed };

const char* modeName(Mode mode) {
    switch (mode) {
        case Mode::Normal: return "NORMAL_APPROACH";
        case Mode::Correction: return "CORRECTION";
        case Mode::Recovery: return "RECOVERY";
        case Mode::Final: return "FINAL_APPROACH";
        case Mode::Pickup: return "PICKUP";
        case Mode::Complete: return "COMPLETE";
        case Mode::Failed: return "FAILED";
    }
    return "UNKNOWN";
}

struct RangeWindow {
    int raw = 0;
    int median = 0;
    int confidence = 0;
    int clearSamples = 0;
    bool ready = false;

    void update(pros::Distance& sensor, int maxMm, int maxSpreadMm) {
        raw = sensor.get();
        if (raw == PROS_ERR || raw <= 0 || raw > maxMm) {
            // Only a positive out-of-range return counts as a clear beam.
            clearSamples = raw != PROS_ERR && raw > maxMm ? std::min(clearSamples + 1, 3) : 0;
            count = 0;
            median = 0;
            confidence = 0;
            ready = false;
            return;
        }
        clearSamples = 0;
        samples[next] = raw;
        next = (next + 1) % windowSize;
        count = std::min(count + 1, windowSize);
        if (count < windowSize) return;

        int sorted[windowSize];
        std::copy_n(samples, windowSize, sorted);
        std::sort(sorted, sorted + windowSize);
        median = sorted[1];
        const bool stable = sorted[2] - sorted[0] <= maxSpreadMm;
        confidence = stable ? std::min(confidence + 1, 5) : std::max(confidence - 2, 0);
        ready = stable && confidence >= 2;
    }

private:
    static constexpr int windowSize = 3;
    int samples[windowSize]{};
    int next = 0;
    int count = 0;
};

double filterStep(double previous, double sample, double dt, double timeConstant) {
    return previous + (sample - previous) * dt / (timeConstant + dt);
}

struct AlignmentPD {
    double error = 0.0;
    double derivative = 0.0;
    double proportionalPower = 0.0;
    double derivativePower = 0.0;

    void update(double differenceMm, double dt, bool continuous) {
        const double previous = error;
        error = filterStep(error, std::clamp(differenceMm, -maxErrorMm, maxErrorMm),
                           dt, errorFilterSeconds);
        const double effectiveError = deadband(error);
        // Differentiate the same error used for P, including the deadband.
        const double slope = std::clamp((effectiveError - deadband(previous)) / dt,
                                        -maxDerivativeMmPerSec, maxDerivativeMmPerSec);
        derivative = hasHistory && continuous ?
                     filterStep(derivative, slope, dt, derivativeFilterSeconds) : 0.0;
        hasHistory = true;
        proportionalPower = steeringDirection * kp * effectiveError;
        derivativePower = effectiveError != 0.0 ? steeringDirection * kd * derivative : 0.0;
    }

    double output() const {
        return std::clamp(proportionalPower + derivativePower, -maxSteering, maxSteering);
    }

private:
    bool hasHistory = false;

    static double deadband(double value) {
        return std::copysign(std::max(0.0, std::abs(value) - alignmentDeadbandMm), value);
    }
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

bool validHeading(double heading) {
    return std::isfinite(heading) && heading != PROS_ERR_F;
}
} // namespace

void run(pros::Distance& leftSensor, pros::Distance& rightSensor, pros::Imu& inertial) {
    const auto stopDrive = [] { chassis.tank(0, 0, true); };
    Mode mode = Mode::Recovery;
    const auto transition = [&](Mode next, const char* reason) {
        if (next == mode) return;
        std::printf("PD stack %s -> %s: %s\n", modeName(mode), modeName(next), reason);
        mode = next;
    };
    const auto fail = [&](const char* reason) {
        stopDrive();
        lift.stop();
        transition(Mode::Failed, reason);
    };

    if (chassis.isInMotion()) {
        chassis.cancelAllMotions();
        fail("another chassis motion was active");
        return;
    }
    stopDrive();
    if (!validHeading(inertial.get_rotation())) {
        fail("IMU unavailable");
        return;
    }

    RangeWindow left, center, right;
    AlignmentPD alignment;
    double steering = 0.0;
    double forward = 0.0;
    int closeSamples = 0;
    int distancePowerCap = maxForward;
    bool finalApproach = false;
    double finalHeading = 0.0;
    const auto start = pros::millis();
    auto lastSample = start - loopMs;
    auto lastTelemetry = start - telemetryMs;
    std::printf("PD stack RECOVERY: acquiring initial sensor confidence\n");

    while (pros::millis() - start < approachTimeoutMs) {
        if (cancelled()) {
            fail("X cancelled approach");
            return;
        }
        const auto now = pros::millis();
        const auto elapsed = now - lastSample;
        const double dt = std::clamp(elapsed, std::uint32_t{1}, maxDerivativeIntervalMs) / 1000.0;
        lastSample = now;
        left.update(leftSensor, maxSideMm, sideSpreadMm);
        center.update(distanceSensor, maxCenterMm, centerSpreadMm);
        right.update(rightSensor, maxSideMm, sideSpreadMm);
        const double heading = inertial.get_rotation();
        if (!validHeading(heading)) {
            fail("IMU lost");
            return;
        }
        if (cancelled()) {
            fail("X cancelled approach");
            return;
        }
        if (pros::millis() - start >= approachTimeoutMs) break;

        const int centerMm = std::max(0, center.median - centerOffsetMm);
        const bool rawClose = center.raw > 0 && center.raw <= pickupDistanceMm + centerOffsetMm;
        closeSamples = center.ready && rawClose && centerMm <= pickupDistanceMm ? closeSamples + 1 : 0;
        const bool leftOnTarget = left.ready && std::abs(left.median - center.median) <= sideTargetToleranceMm;
        const bool rightOnTarget = right.ready && std::abs(right.median - center.median) <= sideTargetToleranceMm;
        const bool leftClear = left.clearSamples >= 3;
        const bool rightClear = right.clearSamples >= 3;
        const bool usableSides = leftOnTarget && rightOnTarget;
        // Keep a reduced forward approach if the center and one side still
        // see the target, or if the target fits between two clear side beams.
        const bool centerOnly = leftOnTarget || rightOnTarget || (leftClear && rightClear);
        if (!finalApproach && center.ready && centerMm <= finalDistanceMm) {
            finalApproach = true;
            finalHeading = heading;
        }

        double pdPower = 0.0;
        double headingError = 0.0;
        double headingPower = 0.0;
        int throttle = 0;
        int turn = 0;
        if (!center.ready || (!finalApproach && !usableSides && !centerOnly) || rawClose) {
            stopDrive();
            steering = 0.0;
            forward = 0.0;
            alignment = {};
            transition(center.ready && rawClose ? Mode::Final : Mode::Recovery,
                       !center.ready ? "waiting for reliable center range" :
                       rawClose ? "confirming pickup range while stopped" : "side readings uncertain");
        } else {
            if (usableSides) {
                // Positive error means the right beam is closer, so steer clockwise.
                alignment.update(left.median - right.median, dt, elapsed <= maxDerivativeIntervalMs);
            } else {
                alignment = {};
            }
            if (finalApproach) {
                headingError = finalHeading - heading;
                headingPower = std::clamp(headingError * headingGain,
                                          -maxHeadingCorrection, maxHeadingCorrection);
            }
            pdPower = alignment.output() * (finalApproach ? finalPDScale : 1.0);
            const double turnCap = finalApproach ? finalMaxSteering : maxSteering;
            const double requestedSteering = std::clamp(pdPower + headingPower, -turnCap, turnCap);
            const double steeringStep = steeringSlewRate * dt;
            steering = std::clamp(steering + std::clamp(requestedSteering - steering,
                                                       -steeringStep, steeringStep), -turnCap, turnCap);

            const int stagePower = finalApproach ? finalPower : centerMm <= closeDistanceMm ? closePower :
                                   centerMm <= medDistanceMm ? mediumPower : farPower;
            distancePowerCap = std::min(distancePowerCap, stagePower);
            const int activePowerCap = !finalApproach && !usableSides ?
                                       std::min(distancePowerCap, centerOnlyPower) : distancePowerCap;
            const double slowdown = std::clamp(
                (std::abs(alignment.error) - alignmentSlowdownStartMm) /
                (alignmentSlowdownFullMm - alignmentSlowdownStartMm), 0.0, 1.0);
            const double requestedForward = activePowerCap * (1.0 - slowdown * maxAlignmentSlowdown);
            forward = std::min(requestedForward, forward + forwardRiseRate * dt);
            throttle = static_cast<int>(std::lround(forward));
            turn = std::clamp(static_cast<int>(std::lround(steering)), -throttle, throttle);
            throttle = std::min(throttle, maxForward - std::abs(turn));
            chassis.tank(throttle + turn, throttle - turn, true);
            transition(finalApproach ? Mode::Final : slowdown > 0.0 ? Mode::Correction : Mode::Normal,
                       finalApproach ? "center in final range" : slowdown > 0.0 ?
                       "slowing for filtered alignment error" : usableSides ?
                       "tracking stack" : "reduced forward power while side pair reacquires");
        }

        if (now - lastTelemetry >= telemetryMs || closeSamples >= pickupSamples) {
            lastTelemetry = now;
            std::printf("PD stack %s L=%d/%d C=%d/%d R=%d/%d conf=%d/%d/%d "
                        "error=%+.1f P=%+.2f D=%+.2f PD=%+.2f rate=%+.1f "
                        "imu=%.1f headingErr=%+.1f headingPower=%+.2f turn=%+d fwd=%d\n",
                        modeName(mode), left.raw, left.median, center.raw, centerMm, right.raw, right.median,
                        left.confidence, center.confidence, right.confidence, alignment.error,
                        alignment.proportionalPower, alignment.derivativePower, pdPower,
                        alignment.derivative, heading, headingError, headingPower, turn, throttle);
        }
        if (closeSamples >= pickupSamples) {
            stopDrive();
            if (cancelled()) {
                fail("X cancelled before pickup");
                return;
            }
            if (!enableAutomaticPickup) {
                transition(Mode::Complete, "pickup range confirmed; automatic pickup disabled");
                return;
            }
            transition(Mode::Pickup, "pickup range confirmed");
            claw.close();
            if (!waitForPickup(clawCloseMs)) {
                fail("X cancelled during claw closure");
                return;
            }
            lift.manual(liftPower);
            if (!waitForPickup(liftRaiseMs)) {
                fail("X cancelled while raising lift");
                return;
            }
            lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
            lift.stop();
            transition(Mode::Complete, "lift raise complete");
            return;
        }
        pros::delay(loopMs);
    }
    fail("approach timeout");
}
} // namespace pdStackPickup
