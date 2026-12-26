#pragma once

namespace constants {

    constexpr int objectDetectionMaxMm = 115;

    // Arcade turn power per millimetre of right-wall gap error.
    constexpr float wallFollow_kP = 0.480f;
    constexpr float wallHeading_kP = 1.28f; // Turn power per degree from the starting heading.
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
