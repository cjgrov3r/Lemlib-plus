#pragma once

#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/distance.hpp"
#include <initializer_list>
#include <vector>

/**
 * One distance sensor and where it is mounted on the robot.
 *
 * xOffset / yOffset: inches from the robot's tracking centre (the point odometry tracks).
 *     x = right is positive, left is negative
 *     y = forward is positive, back is negative
 * facing: which way the sensor points, in degrees relative to the robot's front.
 *     0 = forward, 90 = right, 180 = back, 270 = left
 */
struct DistSensor {
        DistSensor(int8_t port, float xOffset, float yOffset, float facing)
            : sensor(port), xOffset(xOffset), yOffset(yOffset), facing(facing) {}

        pros::Distance sensor;
        float xOffset;
        float yOffset;
        float facing;
};

/**
 * Corrects odometry using distance sensors pointed at the field walls.
 *
 * It does NOT make a new zero. It works out where the robot really is on the field,
 * then converts that back into the same coordinates your auton already uses
 * ((0,0) = where the robot started), and puts the corrected x / y into the chassis.
 * Heading is left alone (the IMU handles that).
 *
 * To do that it needs to know where the robot started on the field: the same X / Y / Heading
 * the PID tuner shows under "Set start" (X/Y in inches from the field centre, heading 0 = up).
 */
class DistanceReset {
    public:
        /**
         * @param chassis the chassis whose pose gets corrected
         * @param sensors every distance sensor on the robot, e.g. {&leftDist, &backDist}
         * @param startX where the robot starts on the field, inches from centre (from the tuner's Set start)
         * @param startY where the robot starts on the field, inches from centre (from the tuner's Set start)
         * @param startHeading the robot's starting heading on the field, degrees, 0 = up (from the tuner's Set start)
         */
        DistanceReset(lemlib::Chassis& chassis, std::initializer_list<DistSensor*> sensors, float startX,
                      float startY, float startHeading);

        /**
         * Correct the pose using every sensor that can see a wall.
         * Waits for the current motion to finish first, since readings are only good while still.
         * @return how many axes were corrected (0 = nothing changed, 1 = x or y, 2 = both)
         */
        int reset();

        /** Same as reset(), but only uses the sensors listed, e.g. distReset.reset({&leftDist}) */
        int reset(std::initializer_list<DistSensor*> only);

        /** Change the start pose (field coordinates) if you start in a different spot for a different auton. */
        void setStartPose(float x, float y, float heading);

        /**
         * Distance from the field centre to the inside face of each wall, inches (default 72).
         * Measure your field: (wall-to-wall distance) / 2. Keep it the same as the tuner uses.
         */
        void setFieldHalf(float inches);

        /** Ignore a reading if it disagrees with odometry by more than this many inches (default 6). */
        void setMaxCorrection(float inches);

        /** Ignore a sensor if it hits the wall at more than this angle off square, degrees (default 25). */
        void setMaxAngle(float degrees);

        /** Print what each reset did to the terminal (default on). */
        void setVerbose(bool on);
    private:
        int resetWith(const std::vector<DistSensor*>& use);
        lemlib::Chassis& chassis;
        std::vector<DistSensor*> sensors;
        float startX, startY, startHeading;
        float fieldHalf = 72;
        float maxCorrection = 6;
        float maxAngle = 25;
        bool verbose = true;
};
