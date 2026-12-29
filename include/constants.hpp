#pragma once

#include <array>

namespace constants {

    constexpr int objectDetectionMaxMm = 115;

    // Matchload height followed by the four scoring heights, in motor encoder degrees.
    constexpr int matchloadLiftDegrees = 190;
    constexpr std::array<int, 5> liftStageDegrees{matchloadLiftDegrees, 400, 720, 1170, 1620};

    constexpr float wallToleranceMm = 5.0f;
    constexpr float wallHeadingToleranceDeg = 5.0f;

    // linear controller
    constexpr float linear_kP = 8.5;
    constexpr float linear_kI = 0;
    constexpr float linear_kD = 48; //60
    constexpr float linear_antiWindup = 3;
    constexpr float linear_smallError = 1;
    constexpr int linear_smallTimeout = 100;
    constexpr float linear_largeError = 3;
    constexpr int linear_largeTimeout = 500;
    constexpr float linear_slew = 7.5;

    // angular controller
    constexpr float angular_kP = 3; //2, but slower
    constexpr float angular_kI = 0;
    constexpr float angular_kD = 25; // 14.88 but slower
    constexpr float angular_antiWindup = 3;//3
    constexpr float angular_smallError = 0;//0
    constexpr int angular_smallTimeout = 100; //100
    constexpr float angular_largeError = 3; //3
    constexpr int angular_largeTimeout = 500; //500
    constexpr float angular_slew = 0;

   // ---------------------------------------------------------

    // // linear controller
    // constexpr float linear_kP = 7;
    // constexpr float linear_kI = 0;
    // constexpr float linear_kD = 42.8;
    // constexpr float linear_antiWindup = 3;
    // constexpr float linear_smallError = 1;
    // constexpr int linear_smallTimeout = 100;
    // constexpr float linear_largeError = 3;
    // constexpr int linear_largeTimeout = 500;
    // constexpr float linear_slew = 20;

    // // angular controller
    // constexpr float angular_kP = 5;
    // constexpr float angular_kI = 0;
    // constexpr float angular_kD = 50; // 40
    // constexpr float angular_antiWindup = 0;
    // constexpr float angular_smallError = 0;
    // constexpr int angular_smallTimeout = 0;
    // constexpr float angular_largeError = 0;
    // constexpr int angular_largeTimeout = 0;
    // constexpr float angular_slew = 0;

   // ---------------------------------------------------------


    // // profile wrappers
    // constexpr int profileDriveMaxSpeed = 90;
    // constexpr int profileTurnMaxSpeed = 80;
}
