#pragma once

#include "main.h"

/**
 * @brief Two-motor lift that moves to a height in inches.
 *
 * Lift L and Lift R are mounted facing each other, so they must spin opposite ways.
 * Pass Lift R's port as negative (reversed) so a positive command moves both motors UP.
 *
 * multiplier = motor degrees per inch of lift travel. Tune it on the robot:
 *   1. Call lift.moveTo(10, 80) (or any height).
 *   2. Measure how high it actually went.
 *   3. new multiplier = old multiplier * (10 / measured height).
 *   Repeat until the measured height matches what you typed.
 */
class Lift {
    public:
        Lift(std::int8_t leftPort, std::int8_t rightPort, pros::MotorGears gearset, float multiplier);

        /**
         * @brief Move the lift to a height.
         *
         * @param heightInches target height in inches above where the lift was zeroed
         * @param speed speed out of 127
         * @param wait true = block until the lift gets there (or the timeout runs out)
         * @param timeout max time to wait in milliseconds (only used when wait is true)
         */
        void moveTo(float heightInches, int speed, bool wait = true, int timeout = 3000);

        /** Current lift height in inches (average of both motors). */
        float getHeight();

        /** Treat the lift's current position as 0 inches. Call this with the lift all the way down. */
        void zero();

        /** Change the degrees-per-inch multiplier while tuning. */
        void setMultiplier(float multiplier);

        /** How close (inches) counts as "arrived" when waiting. Default 0.25". */
        void setTolerance(float inches);
    private:
        pros::Motor liftL;
        pros::Motor liftR;
        float multiplier;
        float tolerance = 0.25;
        float maxRpm;
};
