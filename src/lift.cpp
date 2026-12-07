#include "lift.hpp"
#include <algorithm>
#include <cmath>

static float gearsetMaxRpm(pros::MotorGears gearset) {
    switch (gearset) {
        case pros::MotorGears::red: return 100;
        case pros::MotorGears::blue: return 600;
        default: return 200; // green
    }
}

Lift::Lift(std::int8_t leftPort, std::int8_t rightPort, pros::MotorGears gearset, float multiplier)
    : liftL(leftPort, gearset, pros::MotorEncoderUnits::degrees),
      liftR(rightPort, gearset, pros::MotorEncoderUnits::degrees),
      multiplier(multiplier),
      maxRpm(gearsetMaxRpm(gearset)) {
    liftL.set_brake_mode(pros::MotorBrake::hold);
    liftR.set_brake_mode(pros::MotorBrake::hold);
}

void Lift::moveTo(float heightInches, int speed, bool wait, int timeout) {
    speed = std::clamp(std::abs(speed), 1, 127);
    const int rpm = std::max(1, static_cast<int>(std::lround(speed / 127.0f * maxRpm)));
    const double targetDeg = heightInches * multiplier;

    // the motors run their own position control, so the lift holds its height afterwards
    liftL.move_absolute(targetDeg, rpm);
    liftR.move_absolute(targetDeg, rpm);

    if (!wait) return;
    const std::uint32_t start = pros::millis();
    while (std::fabs(getHeight() - heightInches) > tolerance && pros::millis() - start < (std::uint32_t)timeout) {
        pros::delay(10);
    }
}

float Lift::getHeight() {
    const double avgDeg = (liftL.get_position() + liftR.get_position()) / 2.0;
    return avgDeg / multiplier;
}

void Lift::zero() {
    liftL.tare_position();
    liftR.tare_position();
}

void Lift::setMultiplier(float m) { multiplier = m; }

void Lift::setTolerance(float inches) { tolerance = std::fabs(inches); }
