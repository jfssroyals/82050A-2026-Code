#include "intake.hpp"
#include <algorithm>

// Constructor: Initializes the motor on the given port
Intake::Intake(int motorPort) 
    : motor(motorPort, pros::MotorGearset::green) {
    motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
}

void Intake::spinInward(int speed) {
    // if (isSpinningInward && isRunning){
    //     motor.move(0); 
    //     isRunning = false;
    // }
    // else{
        motor.move(std::clamp(speed, 0, 127));
        // isRunning = true;
        // isSpinningInward = true;
    // }
}

void Intake::spinOutward(int speed) {
    motor.move(-std::clamp(speed, 0, 127));
}

void Intake::stop() {
    motor.brake(); // Uses the configured coast mode.
    // if (!isSpinningInward && isRunning){
    //     motor.move(0); 
    //     isRunning = false;
    // }
    // else {
    //     motor.move(-127); 
    //     isRunning = true;
    //     isSpinningInward = false;
    // }
}
