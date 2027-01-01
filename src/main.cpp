#include "main.h"
#include "lemlib/api.hpp"

#include "autons.hpp"
#include "constants.hpp"
#include "selector.hpp"

#include "lift.hpp"
#include "claw.hpp"
#include "pros/rtos.hpp"
#include "wrist.hpp"
#include "intake.hpp"
#include "pros/misc.h"
#include "pros/optical.hpp"
#include "ui_renderer.hpp"
#include <cstdio>
#include <cerrno>
#include "leds.hpp"

pros::Controller controller(pros::E_CONTROLLER_MASTER);

Claw claw('B');
Wrist wrist('A');

AutonSelector selector;

Lift lift(-9, 2);

Intake intake(1);

pros::Distance distanceSensor(6);
pros::Distance objectSensor(4);
pros::Distance rightSideDistanceSensor(11);
pros::Distance frontDistanceSensor(3);
pros::Distance leftClawDistance(8);
pros::Distance rightClawDistance(7);

pros::Optical sideToggleOptical(5);

namespace {
constexpr int sideToggleOuttakeSpeed = 127;
constexpr int sideToggleReverseSpeed = 40;
constexpr std::uint32_t sideToggleReverseMs = 15;
constexpr double sideToggleOpticalIntegrationMs = 20;

const char* opticalColorName(OpticalColor color) {
    switch (color) {
        case OpticalColor::Red: return "RED";
        case OpticalColor::Yellow: return "YELLOW";
        case OpticalColor::Blue: return "BLUE";
        default: return "UNKNOWN";
    }
}

// Set to Red or Blue for automatic color rejection.
constexpr OpticalColor sideToggleTargetColor = OpticalColor::Blue;
}

constexpr std::uint32_t objectDetectionTimeMs = 1000;


// drivetrain motors
pros::MotorGroup leftMotors({-16, -19, -18});
pros::MotorGroup rightMotors({17, 15, 20});


// sensors
pros::Imu imu(12);

pros::Rotation horizontalEnc(13);
pros::Rotation verticalEnc(14);


lemlib::TrackingWheel horizontal(
    &horizontalEnc,
    2.0f,
    -0.6//-0.194
);

lemlib::TrackingWheel vertical(
    &verticalEnc,
    2.0f,
    1.25
);


// drivetrain
lemlib::Drivetrain drivetrain(
    &leftMotors,
    &rightMotors,
    10.06,
    lemlib::Omniwheel::NEW_275,
    450,
    8
);


// PID settings
lemlib::ControllerSettings linearController(
    constants::linear_kP,
    constants::linear_kI,
    constants::linear_kD,
    constants::linear_antiWindup,
    constants::linear_smallError,
    constants::linear_smallTimeout,
    constants::linear_largeError,
    constants::linear_largeTimeout,
    constants::linear_slew
);

lemlib::ControllerSettings angularController(
    constants::angular_kP,
    constants::angular_kI,
    constants::angular_kD,
    constants::angular_antiWindup,
    constants::angular_smallError,
    constants::angular_smallTimeout,
    constants::angular_largeError,
    constants::angular_largeTimeout,
    constants::angular_slew
);


// odometry sensors
lemlib::OdomSensors sensors(
    nullptr,
    &vertical,
    &horizontal,
    nullptr,
    &imu
);


// drive curves
constexpr int driveStickDeadband = 3;
lemlib::ExpoDriveCurve throttleCurve(
    driveStickDeadband,
    5,
    1.019
);

lemlib::ExpoDriveCurve steerCurve(
    driveStickDeadband,
    4,
    1.03
);


// chassis
lemlib::Chassis chassis(
    drivetrain,
    linearController,
    angularController,
    sensors,
    &throttleCurve,
    &steerCurve
);


void telemetryTask() {

    // Object detection tracking variables.
    bool trackingObject = false;
    std::uint32_t objectDetectedSince = 0;

    while (true) {

        if (selector.isTelemetryVisible()) {

            // ==========================================
            // 1. READ ROBOT DATA
            // ==========================================

            const lemlib::Pose pose = chassis.getPose();


            const int distance = distanceSensor.get_distance();

            const int horizontalPosition =
                horizontalEnc.get_position();

            const int objectDistance = objectSensor.get();
            const int sideDistance = rightSideDistanceSensor.get();
            const int sideDistanceError = sideDistance == PROS_ERR ? errno : 0;

            // ==========================================
            // 2. OBJECT DETECTION LOGIC
            // ==========================================

            const bool objectPresent =
                objectDistance != PROS_ERR &&
                objectDistance > 0 &&
                objectDistance < constants::objectDetectionMaxMm;

            const std::uint32_t now = pros::millis();

            const char* objectStatus;

            if (!objectPresent) {

                trackingObject = false;
                objectStatus = "No object detected";

            } else {

                if (!trackingObject) {

                    trackingObject = true;
                    objectDetectedSince = now;

                }

                if (now - objectDetectedSince >
                    objectDetectionTimeMs) {

                    objectStatus = "Object detected";

                } else {

                    objectStatus = "Detecting...";

                }
            }

            // ==========================================
            // 3. PREPARE DISPLAY STRINGS
            // ==========================================

            char line1[40];
            char line2[32];
            char line3[32];
            char line4[40];
            char line5[40];
            char line6[40];
            char sideDistanceLine[32];
            char opticalLine[40];
            const double opticalHue = sideToggleOptical.get_hue();
            const int opticalProximity = sideToggleOptical.get_proximity();
            if (opticalProximity < 0 || opticalProximity > 255 ||
                !(opticalHue >= 0 && opticalHue < 360)) {
                std::snprintf(opticalLine, sizeof(opticalLine), "OPTICAL: SENSOR ERROR");
            } else {
                std::snprintf(opticalLine, sizeof(opticalLine), "OPT: %s H:%.0f P:%d",
                              opticalColorName(classifyOpticalHue(opticalHue)),
                              opticalHue, opticalProximity);
            }

            std::snprintf(
                line1, sizeof(line1),
                "X: %.1f Y: %.1f",
                pose.x, pose.y
            );

            std::snprintf(
                line2, sizeof(line2),
                "HEADING: %.1f",
                pose.theta
            );

            std::snprintf(
                line3, sizeof(line3),
                "DIST: %d MM",
                distance
            );

            std::snprintf(
                line4, sizeof(line4),
                "H-ENC: %ld",
                static_cast<long>(horizontalPosition)
            );

            if (objectDistance == PROS_ERR) {

                std::snprintf(
                    line5, sizeof(line5),
                    "OBJECT SENSOR: ERROR"
                );

            } else {

                std::snprintf(
                    line5, sizeof(line5),
                    "OBJECT DIST: %d MM",
                    objectDistance
                );
            }

            std::snprintf(
                line6, sizeof(line6),
                "STATUS: %s",
                objectStatus
            );

            if (sideDistance == PROS_ERR) {
                const char* reason = sideDistanceError == ENODEV ? "NO SENSOR" : "ERROR";
                std::snprintf(sideDistanceLine, sizeof(sideDistanceLine),
                              "SIDE P20: %s (%d)", reason, sideDistanceError);
            } else if (sideDistance == 9999) {
                std::snprintf(sideDistanceLine, sizeof(sideDistanceLine), "SIDE DIST: NO TARGET");
            } else {
                std::snprintf(sideDistanceLine, sizeof(sideDistanceLine), "SIDE DIST: %d MM", sideDistance);
            }

            // ==========================================
            // 4. DRAW TELEMETRY DASHBOARD
            // ==========================================

            ui::clear();

            ui::drawText(
                10, 15,
                "ROBOT TELEMETRY",
                pros::Color::green, 2
            );

            const char* const rows[] = {
                opticalLine, line1, line2, sideDistanceLine, line3, line4, line5, line6
            };
            const int rowHeight = (ui::height() - 65) / (sizeof(rows) / sizeof(rows[0]));
            int rowY = 65;
            for (const char* row : rows) {
                ui::drawText(10, rowY, row);
                rowY += rowHeight;
            }
        }

        pros::delay(100);
    }
}


// initialize function. Runs on program startup

void initialize() {

    // ==========================================
    // 1. INITIALIZATION
    // ==========================================

    controller.rumble("..");
    pros::lcd::initialize();
    sideToggleOptical.set_led_pwm(75);
    sideToggleOptical.set_integration_time(sideToggleOpticalIntegrationMs);

    startLeds();

    // ==========================================
    // 2. CALIBRATION
    // ==========================================

    chassis.calibrate();

    // ==========================================
    // 3. MECHANISM INITIALIZATION
    // ==========================================

    lift.home();
    // claw.open();

    // pros::delay(1000);

    // claw.close();

    // pros::delay(200);

    // lift.foldInSize(wrist);
    // chassis.setPose(0, 0, 0);

    // ==========================================
    // 4. AUTONOMOUS SELECTOR AND TELEMETRY
    // ==========================================

    selector.setOrientation(AutonSelector::Orientation::Portrait);
    selector.initialize();

    static pros::Task* telemetryTaskHandle = nullptr;

    if (telemetryTaskHandle == nullptr) {

        telemetryTaskHandle = new pros::Task(telemetryTask);

    }
}



/**
 * runs after initialize if the robot is connected to field control
 */
void competition_initialize() {}

void disabled() {
    cancel_intake_pick_up();
    lift.stop();
    selector.clearConfirmation();
    selector.render();
}


void autonomous() {

    new_three_stack();
    // three_stack_mirrored();
    // const int selectedId = selector.getConfirmedAuton();

    // if (selectedId == -1) {
    //     pros::lcd::print(5, "ERROR: No auton confirmed!");
    //     controller.rumble("---");
    //     return;
    // }

    // switch (selectedId) {
    //     case 0:
    //         twoStackAWP();
    //         break;
    //     case 1:
    //         threeStack();
    //         break;
    //     default:
    //         pros::lcd::print(5, "Invalid auton ID!");
    //         controller.rumble("---");
    //         return;
    // }

    // chassis.waitUntilDone();

    // pros::lcd::print(5, "Auton completed!");
    // controller.rumble("..");

}


enum class AutoGrabState {
    ARMED,
    DISARMED,
    WAITING_FOR_CLEAR
};


void opcontrol() {

    // =========================================
    // DRIVER CONTROL INITIALIZATION
    // =========================================

    if (!lift.homeIfNeeded()) std::puts("Lift homing failed. Pickup height unavailable.");
    lift.getMotorGroup().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

    bool drivetrainLocked = false;
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    enum class SideToggleState { Idle, Rotating, Reversing };
    bool automaticSideToggleEnabled = false;
    auto sideToggleState = SideToggleState::Idle;
    std::uint32_t sideToggleReverseStartedAt = 0;
    constexpr std::uint32_t downIntakeDurationMs = 200;
    bool downIntakeActive = false;
    std::uint32_t downIntakeStartedAt = 0;

    AutoGrabState autoGrabState = AutoGrabState::ARMED;
    std::uint32_t distanceClearStart = 0;
    bool autoGrabLiftActive = false;
    std::uint32_t autoGrabLiftStartedAt = 0;
    constexpr std::uint32_t autoGrabLiftDurationMs = 100;

    while (true) {

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP) == 1 &&
            !pros::competition::is_connected()) {
            if (downIntakeActive) {
                intake.stop();
                downIntakeActive = false;
            }
            cancel_intake_pick_up();
            autoGrabLiftActive = false;
            lift.stop();
            chassis.arcade(0, 0);
            sideToggleState = SideToggleState::Idle;
            autoGrabState = AutoGrabState::DISARMED;
            // autonskills2();
            new_three_stack();
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);


            chassis.setBrakeMode(drivetrainLocked ? pros::E_MOTOR_BRAKE_HOLD
                                                  : pros::E_MOTOR_BRAKE_COAST);
            if (drivetrainLocked) {
                leftMotors.move_relative(0, 100);
                rightMotors.move_relative(0, 100);
            }
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            drivetrainLocked = !drivetrainLocked;
            const auto brakeMode = drivetrainLocked ? pros::E_MOTOR_BRAKE_HOLD
                                                    : pros::E_MOTOR_BRAKE_COAST;
            chassis.setBrakeMode(brakeMode);
            if (drivetrainLocked) {
                // Command each drive motor to stay at its current encoder position.
                leftMotors.move_relative(0, 100);
                rightMotors.move_relative(0, 100);
            } else {
                chassis.arcade(0, 0);
            }
            controller.rumble(drivetrainLocked ? "-" : ".");
        }

        // =========================================
        // DRIVER CONTROL
        // This runs even when no auton is selected.
        // =========================================

        if (!drivetrainLocked) {
            const int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
            const int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
            if (leftY >= -driveStickDeadband && leftY <= driveStickDeadband &&
                rightX >= -driveStickDeadband && rightX <= driveStickDeadband) {
                leftMotors.brake();
                rightMotors.brake();
            } else {
                chassis.arcade(leftY, rightX);
            }
        }


        // Down = spin intake inward for 200 ms
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN) == 1) {
            cancel_intake_pick_up();
            sideToggleState = SideToggleState::Idle;
            intake.spinInward();
            downIntakeStartedAt = pros::millis();
            downIntakeActive = true;
        }

        // =========================================
        // B = matchload ready and sensor-triggered pickup
        // =========================================

        if (controller.get_digital_new_press(
                pros::E_CONTROLLER_DIGITAL_B)) {
            downIntakeActive = false;
            sideToggleState = SideToggleState::Idle;
            autoGrabLiftActive = false;
            start_driver_intake_pick_up();
        }


        // A = spin intake inward
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A) == 1) {
            downIntakeActive = false;
            cancel_intake_pick_up();
            sideToggleState = SideToggleState::Idle;
            intake.spinInward();
        }

        // Spin intake outward
        if (controller.get_digital_new_press(
                pros::E_CONTROLLER_DIGITAL_Y)) {
            downIntakeActive = false;
            cancel_intake_pick_up();
            intake.spinOutward();
        }


        // =========================================
        // L1 = WRIST TOGGLE
        // =========================================

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {

            cancel_intake_pick_up();
            wrist.toggle();
        }

        // CLAW: L2 overrides auto-grab, including when opening to score.
        const bool manualClawPressed = controller.get_digital_new_press(
            pros::E_CONTROLLER_DIGITAL_L2);
        if (manualClawPressed) cancel_intake_pick_up();
        // Let the pickup sequence control the claw while it is running.
        if (intake_pick_up_active()) {
            autoGrabState = AutoGrabState::DISARMED;
        }
        const int distance = distanceSensor.get();

        const bool validDistance =
            distance != PROS_ERR && distance > 0;

        const std::uint32_t autoGrabNow = pros::millis();

        if (manualClawPressed) {

            if (claw.isExtended) {
                claw.close();
            }
            else {
                claw.open();
            }

            autoGrabState = AutoGrabState::DISARMED;

        } else {

            switch (autoGrabState) {

                case AutoGrabState::ARMED:

                    if (wrist.isUp &&
                        validDistance &&
                        claw.isExtended &&
                        distance <= 60) {

                        claw.close();
                        lift.manual(127);
                        autoGrabLiftStartedAt = pros::millis();
                        autoGrabLiftActive = true;

                        autoGrabState = AutoGrabState::DISARMED;
                    }

                    break;


                case AutoGrabState::DISARMED:

                    if (wrist.isUp &&
                        validDistance &&
                        claw.isExtended &&
                        distance > 60) {

                        distanceClearStart = autoGrabNow;
                        autoGrabState = AutoGrabState::WAITING_FOR_CLEAR;
                    }

                    break;


                case AutoGrabState::WAITING_FOR_CLEAR:

                    if (!wrist.isUp ||
                        !validDistance ||
                        !claw.isExtended ||
                        distance <= 60) {

                        autoGrabState = AutoGrabState::DISARMED;

                    } else if (autoGrabNow - distanceClearStart >= 200U) {

                        autoGrabState = AutoGrabState::ARMED;
                    }

                    break;
            }
        }


        // =========================================
        // Automatic side-toggle binding disabled. Right arrow controls drivetrain hold.
        // =========================================

        // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
        //     automaticSideToggleEnabled = !automaticSideToggleEnabled;
        // }

        // X = stop the intake and cancel intake sequences.
        if (controller.get_digital(
                pros::E_CONTROLLER_DIGITAL_X)) {
            downIntakeActive = false;
            sideToggleState = SideToggleState::Idle;
            cancel_intake_pick_up();
            intake.stop();
        } else if (downIntakeActive) {
            if (pros::millis() - downIntakeStartedAt >= downIntakeDurationMs) {
                intake.stop();
                downIntakeActive = false;
            }
        } else if (!automaticSideToggleEnabled) {
            if (sideToggleState != SideToggleState::Idle) {
                intake.stop();
                sideToggleState = SideToggleState::Idle;
            }
        } else if (sideToggleState == SideToggleState::Reversing) {
            if (pros::millis() - sideToggleReverseStartedAt >= sideToggleReverseMs) {
                intake.stop();
                sideToggleState = SideToggleState::Idle;
            }
        } else {
            const OpticalColor color = classifyOpticalHue(sideToggleOptical.get_hue());
            const bool shouldRotate =
                color != OpticalColor::Unknown && color != sideToggleTargetColor;

            if (sideToggleState == SideToggleState::Rotating && color == sideToggleTargetColor) {
                intake.spinInward(sideToggleReverseSpeed);
                sideToggleReverseStartedAt = pros::millis();
                sideToggleState = SideToggleState::Reversing;
            } else if (sideToggleState == SideToggleState::Rotating && !shouldRotate) {
                intake.stop();
                sideToggleState = SideToggleState::Idle;
            } else if (sideToggleState == SideToggleState::Idle && shouldRotate &&
                       !intake_pick_up_active()) {
                intake.spinOutward(sideToggleOuttakeSpeed);
                sideToggleState = SideToggleState::Rotating;
            }
        }


        // =========================================
        // LIFT CONTROL
        // =========================================

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            cancel_intake_pick_up();
            autoGrabLiftActive = false;
            lift.manual(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            cancel_intake_pick_up();
            autoGrabLiftActive = false;
            lift.manual(-127);
        } else if (autoGrabLiftActive) {
            // Keep driving responsive while the auto-grab lift pulse runs.
            if (pros::millis() - autoGrabLiftStartedAt >= autoGrabLiftDurationMs) {
                lift.stop();
                autoGrabLiftActive = false;
            }
        } else if (lift.isLowering()) {
            lift.updateLoweringUntilStopped();
        } else if (!intake_pick_up_active()) {
            lift.stop();
        }


        update_intake_pick_up();
        pros::delay(5);
    }
}
