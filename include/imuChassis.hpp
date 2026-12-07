#pragma once

#include "lemlib/api.hpp" // IWYU pragma: keep

/**
 * @brief LemLib chassis whose heading-based turns read ONLY the IMU.
 *
 * turnToHeading and swingToHeading are replaced: the angular PID's feedback comes straight
 * from the inertial sensor (pros::Imu::get_rotation), never from the odometry pose or the
 * tracking wheels. Everything else (odometry, moveToPose, moveToPoint, follow, turnToPoint,
 * swingToPoint, driver control) is stock LemLib.
 *
 * Heading convention matches LemLib: degrees, clockwise positive, 0 = the direction the robot
 * faced when the IMU was calibrated/reset. chassis.setPose() does NOT change the IMU heading;
 * use setImuHeading() for that.
 */
class ImuChassis : public lemlib::Chassis {
    public:
        using lemlib::Chassis::Chassis;

        /** Turn in place to an absolute heading, using the IMU as the only feedback. */
        void turnToHeading(float theta, int timeout, lemlib::TurnToHeadingParams params = {}, bool async = true);

        /** Swing (one side locked) to an absolute heading, using the IMU as the only feedback. */
        void swingToHeading(float theta, lemlib::DriveSide lockedSide, int timeout,
                            lemlib::SwingToHeadingParams params = {}, bool async = true);

        /** Current IMU heading in degrees (continuous, clockwise positive). */
        float getImuHeading();

        /** Redefine the IMU's current heading, e.g. setImuHeading(90) at the start of an auton. */
        void setImuHeading(float theta);

        // ---- the remaining motions are stock LemLib; these only add a PID-log marker ----
        void moveToPoint(float x, float y, int timeout, lemlib::MoveToPointParams params = {}, bool async = true);
        void moveToPose(float x, float y, float theta, int timeout, lemlib::MoveToPoseParams params = {},
                        bool async = true);
        void turnToPoint(float x, float y, int timeout, lemlib::TurnToPointParams params = {}, bool async = true);
        void swingToPoint(float x, float y, lemlib::DriveSide lockedSide, int timeout,
                          lemlib::SwingToPointParams params = {}, bool async = true);

        /**
         * @brief Start streaming PID telemetry over the USB/controller serial link for the PID tuner
         * (tools/pid-tuner). Prints the controller settings, then pose + IMU every intervalMs,
         * plus a marker whenever a motion starts or ends. Use 20 ms over USB, 50 ms over wireless.
         */
        void startPidLog(int intervalMs = 20);
        /** Stop the PID telemetry stream. */
        void stopPidLog();
    private:
        /** Print one line atomically (lines from different tasks never mix). */
        void logLine(const char* fmt, ...);
        /** Log the start of a motion. theta = NAN when the motion has no target heading. */
        void logMotion(const char* type, float x, float y, float theta, int timeout, bool forwards, float maxSpeed,
                       float minSpeed, float earlyExitRange);
        /** Wait for the motion queue like LemLib does, so the marker is printed when the motion really starts. */
        bool waitForMotionSlot();

        pros::Mutex logMutex;
        pros::Task* logTask = nullptr;
        bool logging = false;
        int logInterval = 20;
};
