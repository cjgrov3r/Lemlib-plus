#include "imuChassis.hpp"
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <optional>
#include "lemlib/timer.hpp"

// ---------------------------------------------------------------------------------------------
// PID telemetry for tools/pid-tuner. Line formats (all start with '@' so the tuner can find them):
//   @R,<ms>                                   new run
//   @C,<lin|ang>,kP,kI,kD,windup,smallErr,smallTimeout,largeErr,largeTimeout,slew
//   @M,<ms>,<type>,x,y,theta,timeout,forwards,maxSpeed,minSpeed,earlyExit   motion started
//   @E,<ms>                                   motion ended
//   @T,<ms>,x,y,theta(odom),imuHeading,leftmV,rightmV
// ---------------------------------------------------------------------------------------------

void ImuChassis::logLine(const char* fmt, ...) {
    if (!logging) return;
    char buf[192];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    logMutex.take();
    fputs(buf, stdout);
    fflush(stdout);
    logMutex.give();
}

void ImuChassis::logMotion(const char* type, float x, float y, float theta, int timeout, bool forwards,
                           float maxSpeed, float minSpeed, float earlyExitRange) {
    logLine("@M,%u,%s,%.2f,%.2f,%.2f,%d,%d,%.0f,%.0f,%.2f\n", pros::millis(), type, x, y, theta, timeout,
            forwards ? 1 : 0, maxSpeed, minSpeed, earlyExitRange);
}

void ImuChassis::startPidLog(int intervalMs) {
    logInterval = intervalMs < 10 ? 10 : intervalMs;
    logging = true;
    logLine("@R,%u\n", pros::millis());
    const lemlib::ControllerSettings& l = lateralSettings;
    const lemlib::ControllerSettings& a = angularSettings;
    logLine("@C,lin,%g,%g,%g,%g,%g,%g,%g,%g,%g\n", l.kP, l.kI, l.kD, l.windupRange, l.smallError,
            l.smallErrorTimeout, l.largeError, l.largeErrorTimeout, l.slew);
    logLine("@C,ang,%g,%g,%g,%g,%g,%g,%g,%g,%g\n", a.kP, a.kI, a.kD, a.windupRange, a.smallError,
            a.smallErrorTimeout, a.largeError, a.largeErrorTimeout, a.slew);
    if (logTask != nullptr) return;
    logTask = new pros::Task([this]() {
        int idleSamples = 2;
        while (true) {
            if (logging) {
                const lemlib::Pose pose = getPose();
                const float imu = getImuHeading();
                logLine("@T,%u,%.2f,%.2f,%.2f,%.2f,%d,%d\n", pros::millis(), pose.x, pose.y, pose.theta,
                        std::isfinite(imu) ? imu : pose.theta, (int)drivetrain.leftMotors->get_voltage(),
                        (int)drivetrain.rightMotors->get_voltage());
                // a motion has ended once the chassis has been idle for 2 samples in a row
                // (LemLib briefly releases the motion lock between queued motions)
                if (isInMotion()) idleSamples = 0;
                else if (++idleSamples == 2) logLine("@E,%u\n", pros::millis());
            }
            pros::delay(logInterval);
        }
    });
}

void ImuChassis::stopPidLog() { logging = false; }

bool ImuChassis::waitForMotionSlot() {
    requestMotionStart();
    if (!motionRunning) return false;
    endMotion();
    return true;
}

void ImuChassis::moveToPoint(float x, float y, int timeout, lemlib::MoveToPointParams params, bool async) {
    if (!waitForMotionSlot()) return;
    logMotion("moveToPoint", x, y, NAN, timeout, params.forwards, params.maxSpeed, params.minSpeed,
              params.earlyExitRange);
    lemlib::Chassis::moveToPoint(x, y, timeout, params, async);
}

void ImuChassis::moveToPose(float x, float y, float theta, int timeout, lemlib::MoveToPoseParams params,
                            bool async) {
    if (!waitForMotionSlot()) return;
    logMotion("moveToPose", x, y, theta, timeout, params.forwards, params.maxSpeed, params.minSpeed,
              params.earlyExitRange);
    lemlib::Chassis::moveToPose(x, y, theta, timeout, params, async);
}

void ImuChassis::turnToPoint(float x, float y, int timeout, lemlib::TurnToPointParams params, bool async) {
    if (!waitForMotionSlot()) return;
    logMotion("turnToPoint", x, y, NAN, timeout, params.forwards, params.maxSpeed, params.minSpeed,
              params.earlyExitRange);
    lemlib::Chassis::turnToPoint(x, y, timeout, params, async);
}

void ImuChassis::swingToPoint(float x, float y, lemlib::DriveSide lockedSide, int timeout,
                              lemlib::SwingToPointParams params, bool async) {
    if (!waitForMotionSlot()) return;
    logMotion(lockedSide == lemlib::DriveSide::LEFT ? "swingToPointL" : "swingToPointR", x, y, NAN, timeout,
              params.forwards, params.maxSpeed, params.minSpeed, params.earlyExitRange);
    lemlib::Chassis::swingToPoint(x, y, lockedSide, timeout, params, async);
}

float ImuChassis::getImuHeading() {
    if (sensors.imu == nullptr) return NAN;
    return sensors.imu->get_rotation();
}

void ImuChassis::setImuHeading(float theta) {
    if (sensors.imu != nullptr) sensors.imu->set_rotation(theta);
}

void ImuChassis::turnToHeading(float theta, int timeout, lemlib::TurnToHeadingParams params, bool async) {
    params.minSpeed = std::fabs(params.minSpeed);
    requestMotionStart();
    if (!motionRunning) return;
    if (async) {
        pros::Task task([this, theta, timeout, params]() { turnToHeading(theta, timeout, params, false); });
        endMotion();
        pros::delay(10);
        return;
    }

    logMotion("turnToHeading", NAN, NAN, theta, timeout, true, params.maxSpeed, params.minSpeed,
              params.earlyExitRange);
    const float startTheta = getImuHeading();
    // no usable IMU -> do nothing rather than fall back to odometry
    if (sensors.imu == nullptr || std::isnan(startTheta) || std::isinf(startTheta)) {
        distTraveled = -1;
        endMotion();
        return;
    }

    float prevMotorPower = 0;
    std::optional<float> prevRawDeltaTheta;
    std::optional<float> prevDeltaTheta;
    distTraveled = 0;
    lemlib::Timer timer(timeout);
    angularLargeExit.reset();
    angularSmallExit.reset();
    angularPID.reset();

    while (!timer.isDone() && !angularLargeExit.getExit() && !angularSmallExit.getExit() && motionRunning) {
        const float heading = getImuHeading(); // IMU only
        distTraveled = std::fabs(lemlib::angleError(heading, startTheta, false));

        // once the robot crosses the target, stop forcing a direction
        const float rawDeltaTheta = lemlib::angleError(theta, heading, false);
        if (!prevRawDeltaTheta) prevRawDeltaTheta = rawDeltaTheta;
        if (lemlib::sgn(rawDeltaTheta) != lemlib::sgn(*prevRawDeltaTheta))
            params.direction = lemlib::AngularDirection::AUTO;
        prevRawDeltaTheta = rawDeltaTheta;

        const float deltaTheta = lemlib::angleError(theta, heading, false, params.direction);
        if (!prevDeltaTheta) prevDeltaTheta = deltaTheta;

        // motion chaining exits
        if (params.minSpeed != 0 && std::fabs(deltaTheta) < params.earlyExitRange) break;
        if (params.minSpeed != 0 && lemlib::sgn(deltaTheta) != lemlib::sgn(*prevDeltaTheta)) break;
        prevDeltaTheta = deltaTheta;

        float motorPower = angularPID.update(deltaTheta);
        angularLargeExit.update(deltaTheta);
        angularSmallExit.update(deltaTheta);

        if (motorPower > params.maxSpeed) motorPower = params.maxSpeed;
        else if (motorPower < -params.maxSpeed) motorPower = -params.maxSpeed;
        if (std::fabs(motorPower) < params.minSpeed) motorPower = lemlib::sgn(motorPower) * params.minSpeed;
        if (angularSettings.slew > 0) motorPower = lemlib::slew(motorPower, prevMotorPower, angularSettings.slew);
        prevMotorPower = motorPower;

        drivetrain.leftMotors->move(motorPower);
        drivetrain.rightMotors->move(-motorPower);
        pros::delay(10);
    }

    drivetrain.leftMotors->move(0);
    drivetrain.rightMotors->move(0);
    distTraveled = -1;
    endMotion();
}

void ImuChassis::swingToHeading(float theta, lemlib::DriveSide lockedSide, int timeout,
                                lemlib::SwingToHeadingParams params, bool async) {
    params.minSpeed = std::fabs(params.minSpeed);
    requestMotionStart();
    if (!motionRunning) return;
    if (async) {
        pros::Task task([this, theta, lockedSide, timeout, params]() {
            swingToHeading(theta, lockedSide, timeout, params, false);
        });
        endMotion();
        pros::delay(10);
        return;
    }

    logMotion(lockedSide == lemlib::DriveSide::LEFT ? "swingToHeadingL" : "swingToHeadingR", NAN, NAN, theta,
              timeout, true, params.maxSpeed, params.minSpeed, params.earlyExitRange);
    const float startTheta = getImuHeading();
    if (sensors.imu == nullptr || std::isnan(startTheta) || std::isinf(startTheta)) {
        distTraveled = -1;
        endMotion();
        return;
    }

    // hold the locked side in place for the swing, restore its brake mode afterwards
    pros::MotorGroup* locked =
        lockedSide == lemlib::DriveSide::LEFT ? drivetrain.leftMotors : drivetrain.rightMotors;
    pros::MotorGroup* driven =
        lockedSide == lemlib::DriveSide::LEFT ? drivetrain.rightMotors : drivetrain.leftMotors;
    const pros::MotorBrake prevBrakeMode = locked->get_brake_mode();
    locked->set_brake_mode_all(pros::MotorBrake::hold);

    float prevMotorPower = 0;
    std::optional<float> prevRawDeltaTheta;
    std::optional<float> prevDeltaTheta;
    distTraveled = 0;
    lemlib::Timer timer(timeout);
    angularLargeExit.reset();
    angularSmallExit.reset();
    angularPID.reset();

    while (!timer.isDone() && !angularLargeExit.getExit() && !angularSmallExit.getExit() && motionRunning) {
        const float heading = getImuHeading(); // IMU only
        distTraveled = std::fabs(lemlib::angleError(heading, startTheta, false));

        const float rawDeltaTheta = lemlib::angleError(theta, heading, false);
        if (!prevRawDeltaTheta) prevRawDeltaTheta = rawDeltaTheta;
        if (lemlib::sgn(rawDeltaTheta) != lemlib::sgn(*prevRawDeltaTheta))
            params.direction = lemlib::AngularDirection::AUTO;
        prevRawDeltaTheta = rawDeltaTheta;

        const float deltaTheta = lemlib::angleError(theta, heading, false, params.direction);
        if (!prevDeltaTheta) prevDeltaTheta = deltaTheta;

        if (params.minSpeed != 0 && std::fabs(deltaTheta) < params.earlyExitRange) break;
        if (params.minSpeed != 0 && lemlib::sgn(deltaTheta) != lemlib::sgn(*prevDeltaTheta)) break;
        prevDeltaTheta = deltaTheta;

        float motorPower = angularPID.update(deltaTheta);
        angularLargeExit.update(deltaTheta);
        angularSmallExit.update(deltaTheta);

        if (motorPower > params.maxSpeed) motorPower = params.maxSpeed;
        else if (motorPower < -params.maxSpeed) motorPower = -params.maxSpeed;
        if (std::fabs(motorPower) < params.minSpeed) motorPower = lemlib::sgn(motorPower) * params.minSpeed;
        if (angularSettings.slew > 0) motorPower = lemlib::slew(motorPower, prevMotorPower, angularSettings.slew);
        prevMotorPower = motorPower;

        // positive power = turn clockwise: left side forward, or right side backward
        if (lockedSide == lemlib::DriveSide::LEFT) driven->move(-motorPower);
        else driven->move(motorPower);
        locked->brake();
        pros::delay(10);
    }

    drivetrain.leftMotors->move(0);
    drivetrain.rightMotors->move(0);
    locked->set_brake_mode_all(prevBrakeMode);
    distTraveled = -1;
    endMotion();
}
