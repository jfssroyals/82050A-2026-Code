#include "autons.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace pdStackPickup {
namespace {
// PD TUNING CONSTANTS
constexpr double kp = 0.08;   // Was 0.12
constexpr double kd = 0.008;  // Was 0.010 
constexpr double maxSteering = 16.0; // Was 20.0 16 14
constexpr double initialDeadbandMm = 30.0;
constexpr double nearDeadbandMm = 15.0;
constexpr double farDeadbandMm = 35.0;
constexpr double nearDeadbandDistanceMm = 145.0;
constexpr double farDeadbandDistanceMm = 500.0;
constexpr double maxTurnToForwardRatio = 0.18;
constexpr double errorFilterSeconds = 0.12;
constexpr double derivativeFilterSeconds = 0.16;
constexpr double steeringSlewRate = 75.0; // Power units per second.
constexpr int steeringDirection = 1;
constexpr double finalPDScale = 0.30;  // Was 0.30
constexpr double finalMaxSteering = 5.0; // Was 5.0
constexpr double singleSideErrorMm = 140.0;
constexpr int singleSideSamples = 4; // Was 4
constexpr double maxErrorMm = 220.0;
constexpr double maxDerivativeMmPerSec = 450.0;

constexpr bool enableAutomaticPickup = true;
constexpr int centerOffsetMm = 5;
constexpr int maxCenterMm = 800;
constexpr int maxSideMm = 950;
constexpr int centerSpreadMm = 65;
constexpr int sideSpreadMm = 70;
// A loose range gate rejects unrelated objects without requiring matching ridges.
constexpr int sideTargetToleranceMm = 200;
constexpr int sideAcquisitionRangeMm = 650;
constexpr int minimumRangeWithoutCenterMm = 100;
constexpr int centerAcquisitionMm = 500;
constexpr int centerAcquisitionSamples = 3;
constexpr std::uint32_t targetGraceMs = 120;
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
constexpr int reacquisitionPower = 36;
constexpr double forwardRiseRate = 150.0; // Power units per second.
constexpr double alignmentSlowdownStartMm = 45.0;
constexpr double alignmentSlowdownFullMm = 170.0;
constexpr double maxAlignmentSlowdown = 0.45;

constexpr int liftPower = 127;
constexpr std::uint32_t clawCloseMs = 275;
constexpr std::uint32_t liftRaiseMs = 300;
constexpr std::uint32_t loopMs = 20;
constexpr std::uint32_t maxDerivativeIntervalMs = 100;
constexpr std::uint32_t telemetryMs = 100;
constexpr std::uint32_t approachTimeoutMs = 6000;

enum class Mode { Normal, Correction, Recovery, Final, Pickup, Complete, Failed };
enum class SideEvidence { None, Left, Right, Pair };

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

    void update(double differenceMm, double deadbandMm, double dt, bool continuous) {
        const double previous = error;
        error = filterStep(error, std::clamp(differenceMm, -maxErrorMm, maxErrorMm),
                           dt, errorFilterSeconds);
        const double effectiveError = deadband(error, deadbandMm);
        // Apply the current deadband to both samples so a change in center
        // range alone does not produce a derivative kick.
        const double slope = std::clamp((effectiveError - deadband(previous, deadbandMm)) / dt,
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

    void suspend() {
        derivative = proportionalPower = derivativePower = 0.0;
        hasHistory = false;
    }

private:
    bool hasHistory = false;

    static double deadband(double value, double deadbandMm) {
        return std::copysign(std::max(0.0, std::abs(value) - deadbandMm), value);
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

} // namespace

void run(pros::Distance& leftSensor, pros::Distance& rightSensor) {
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
    RangeWindow left, center, right;
    AlignmentPD alignment;
    double deadbandMm = initialDeadbandMm;
    double steering = 0.0;
    double forward = 0.0;
    int closeSamples = 0;
    int distancePowerCap = maxForward;
    bool finalApproach = false;
    bool centering = false;
    int acquiredSamples = 0;
    SideEvidence previousEvidence = SideEvidence::None;
    SideEvidence pendingSingleSide = SideEvidence::None;
    int singleSamples = 0;
    bool previouslyTowardSide = true;
    const auto start = pros::millis();
    auto lastTarget = start - targetGraceMs;
    auto lastCenter = start - targetGraceMs;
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
        if (cancelled()) {
            fail("X cancelled approach");
            return;
        }
        if (pros::millis() - start >= approachTimeoutMs) break;

        const int centerMm = std::max(0, center.median - centerOffsetMm);
        if (center.ready) {
            const double farWeight = std::clamp(
                (centerMm - nearDeadbandDistanceMm) / (farDeadbandDistanceMm - nearDeadbandDistanceMm),
                0.0, 1.0);
            deadbandMm = nearDeadbandMm + farWeight * (farDeadbandMm - nearDeadbandMm);
        }
        const bool rawClose = center.raw > 0 && center.raw <= pickupDistanceMm + centerOffsetMm;
        closeSamples = center.ready && rawClose && centerMm <= pickupDistanceMm ? closeSamples + 1 : 0;
        if (center.ready) lastCenter = now;
        if (!centering) {
            acquiredSamples = center.ready && centerMm <= centerAcquisitionMm &&
                              center.raw <= centerAcquisitionMm + centerOffsetMm ? acquiredSamples + 1 : 0;
            if (acquiredSamples >= centerAcquisitionSamples) {
                centering = true;
                std::printf("PD stack PHASE_2: center range confirmed (%d mm)\n", centerMm);
            }
        }
        const auto detectsStack = [&](const RangeWindow& side) {
            return side.ready && (center.ready ? std::abs(side.median - center.median) <= sideTargetToleranceMm :
                                                side.median <= sideAcquisitionRangeMm);
        };
        const bool leftDetects = detectsStack(left);
        const bool rightDetects = detectsStack(right);
        const SideEvidence observed = leftDetects && rightDetects ? SideEvidence::Pair :
                                      leftDetects ? SideEvidence::Left :
                                      rightDetects ? SideEvidence::Right : SideEvidence::None;
        const bool singleSide = observed == SideEvidence::Left || observed == SideEvidence::Right;
        if (!singleSide || observed != pendingSingleSide) singleSamples = 0;
        pendingSingleSide = observed;
        if (singleSide) singleSamples = std::min(singleSamples + 1, singleSideSamples);
        const SideEvidence evidence = singleSide && singleSamples < singleSideSamples ?
                                      SideEvidence::None : observed;
        const bool hasTarget = center.ready || observed != SideEvidence::None;
        if (hasTarget) lastTarget = now;
        const bool targetGrace = forward > 0.0 && now - lastTarget < targetGraceMs;
        const bool tooCloseWithoutCenter = !center.ready &&
                                          ((leftDetects && left.median <= minimumRangeWithoutCenterMm) ||
                                           (rightDetects && right.median <= minimumRangeWithoutCenterMm));
        if (center.ready && centerMm <= finalDistanceMm) finalApproach = true;

        double pdPower = 0.0;
        int throttle = 0;
        int turn = 0;
        if (rawClose || tooCloseWithoutCenter || (!hasTarget && !targetGrace)) {
            stopDrive();
            steering = 0.0;
            forward = 0.0;
            if (!hasTarget && !targetGrace) alignment = {};
            else alignment.suspend();
            previousEvidence = SideEvidence::None;
            transition(center.ready && rawClose ? Mode::Final : Mode::Recovery,
                       rawClose ? "confirming pickup range while stopped" :
                       tooCloseWithoutCenter ? "close side target without a reliable center range" :
                       "waiting for reliable target readings");
        } else {
            const bool towardSide = !centering || (!center.ready && now - lastCenter >= targetGraceMs);
            if (evidence == SideEvidence::Pair || evidence == SideEvidence::Left || evidence == SideEvidence::Right) {
                // Positive tank turn drives the left wheels faster. In phase 2
                // a lone side beam calls for a turn away while the center sees the stack.
                const double error = evidence == SideEvidence::Pair ? left.median - right.median :
                                     (evidence == SideEvidence::Right ? 1.0 : -1.0) *
                                     (towardSide ? singleSideErrorMm : -singleSideErrorMm);
                alignment.update(error, deadbandMm, dt, evidence == previousEvidence &&
                                            (evidence == SideEvidence::Pair || towardSide == previouslyTowardSide) &&
                                            elapsed <= maxDerivativeIntervalMs);
                pdPower = alignment.output() * (finalApproach ? finalPDScale : 1.0);
            } else {
                alignment.suspend();
            }
            previousEvidence = evidence;
            previouslyTowardSide = towardSide;
            const double turnCap = finalApproach ? finalMaxSteering : maxSteering;
            const double requestedSteering = std::clamp(pdPower, -turnCap, turnCap);
            const double steeringStep = steeringSlewRate * dt;
            steering = std::clamp(steering + std::clamp(requestedSteering - steering,
                                                       -steeringStep, steeringStep), -turnCap, turnCap);

            const int stagePower = finalApproach ? finalPower : centerMm <= closeDistanceMm ? closePower :
                                   centerMm <= medDistanceMm ? mediumPower : farPower;
            if (center.ready) distancePowerCap = std::min(distancePowerCap, stagePower);
            const int activePowerCap = !center.ready ? std::min(distancePowerCap, reacquisitionPower) :
                                       evidence == SideEvidence::Pair || finalApproach ? distancePowerCap :
                                       std::min(distancePowerCap, centerOnlyPower);
            const double slowdown = std::clamp(
                ((evidence == SideEvidence::None ? 0.0 : std::abs(alignment.error)) - alignmentSlowdownStartMm) /
                (alignmentSlowdownFullMm - alignmentSlowdownStartMm), 0.0, 1.0);
            const double requestedForward = activePowerCap * (1.0 - slowdown * maxAlignmentSlowdown);
            forward = std::min(requestedForward, forward + forwardRiseRate * dt);
            throttle = static_cast<int>(std::lround(forward));
            // Keep the ratio within the cap even when the tank mix reduces
            // throttle to reserve room below maxForward for steering.
            const double ratioThrottle = std::min<double>(throttle, maxForward / (1.0 + maxTurnToForwardRatio));
            const int ratioTurnCap = static_cast<int>(std::floor(ratioThrottle * maxTurnToForwardRatio));
            turn = std::clamp(static_cast<int>(std::lround(steering)), -ratioTurnCap, ratioTurnCap);
            throttle = std::min(throttle, maxForward - std::abs(turn));
            chassis.tank(throttle + turn, throttle - turn, true);
            transition(!center.ready ? Mode::Recovery : finalApproach ? Mode::Final :
                       slowdown > 0.0 ? Mode::Correction : Mode::Normal,
                       !center.ready ? "reacquiring center at reduced power" :
                       finalApproach ? "center in final range" : slowdown > 0.0 ?
                       "slowing for filtered alignment error" : "tracking stack");
        }

        if (now - lastTelemetry >= telemetryMs || closeSamples >= pickupSamples) {
            lastTelemetry = now;
            const auto detection = [](bool detected, const RangeWindow& sensor) {
                return detected ? "hit" : sensor.clearSamples >= 3 ? "clear" : "unknown";
            };
            std::printf("PD stack PHASE_%d %s L=%d/%d C=%d/%d R=%d/%d detect=%s/%s/%s conf=%d/%d/%d "
                        "error=%+.1f deadband=%.1f P=%+.2f D=%+.2f PD=%+.2f rate=%+.1f "
                        "turn=%+d fwd=%d\n",
                        centering ? 2 : 1, modeName(mode), left.raw, left.median, center.raw, centerMm,
                        right.raw, right.median, detection(leftDetects, left), detection(center.ready, center),
                        detection(rightDetects, right),
                        left.confidence, center.confidence, right.confidence,
                        evidence == SideEvidence::None ? 0.0 : alignment.error, deadbandMm,
                        alignment.proportionalPower, alignment.derivativePower, pdPower,
                        alignment.derivative, turn, throttle);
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
