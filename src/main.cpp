#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "imuChassis.hpp"
#include "lift.hpp"
#include "distanceReset.hpp"

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups
pros::MotorGroup leftMotors({-5, 4, -3},
                            pros::MotorGearset::blue); // left motor group - ports 3 (reversed), 4, 5 (reversed)
pros::MotorGroup rightMotors({6, -9, 7}, pros::MotorGearset::blue); // right motor group - ports 6, 7, 9 (reversed)

// lift: Lift L on port 1, Lift R on port 2 (negative = reversed, since the two sides spin opposite ways)
// CHANGE these ports / gearset to match your robot.
// last number = multiplier (motor degrees per inch of lift height) - tune this on the robot
Lift lift(1, -2, pros::MotorGears::green, 50);

// pistons (solenoids plugged into the brain's 3-wire ports)
// CHANGE 'A' / 'B' to the 3-wire ports your solenoids are plugged into
pros::adi::DigitalOut pistonA('A');    // toggled with the A button
pros::adi::DigitalOut pistonDown('B'); // toggled with the down arrow

// Inertial Sensor on port 10
pros::Imu imu(10);

// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 20, not reversed
pros::Rotation horizontalEnc(20);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
pros::Rotation verticalEnc(-11);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_275, -5.75);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_275, -2.5);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              10, // 10 inch track width
                              lemlib::Omniwheel::NEW_4, // using new 4" omnis
                              360, // drivetrain rpm is 360
                              2 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(10, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            3, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in inches
                                            500, // large error range timeout, in milliseconds
                                            20 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(2, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             10, // derivative gain (kD)
                                             3, // anti windup
                                             1, // small error range, in degrees
                                             100, // small error range timeout, in milliseconds
                                             3, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);

// sensors for odometry
lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            &horizontal, // horizontal tracking wheel
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);

// create the chassis
// ImuChassis = LemLib chassis whose turnToHeading/swingToHeading read only the IMU
ImuChassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

// distance sensors used to correct odometry against the walls
// DistSensor name(port, x offset, y offset, facing)
//   x offset: inches right of the tracking centre (left = negative)
//   y offset: inches forward of the tracking centre (back = negative)
//   facing:   0 = forward, 90 = right, 180 = back, 270 = left
// CHANGE the ports / offsets to match your robot. Add or remove sensors as needed.
DistSensor leftDist(12, -6.0, 0.0, 270);
DistSensor backDist(13, 0.0, -7.0, 180);

// distReset(chassis, {every sensor}, start X, start Y, start heading)
// start X / Y / heading = where the robot starts ON THE FIELD: copy them from the PID tuner's "Set start"
// (X / Y in inches from the field centre, heading 0 = facing up the map). This is NOT a new zero:
// your auton coordinates still have (0,0) where the robot starts.
DistanceReset distReset(chassis, {&leftDist, &backDist}, 0, 0, 0);

/**
 * Fix the robot's x / y using both distance sensors.
 * Call it after a motion, with the robot within 10 degrees of square to the wall(s).
 * Waits for the motion to finish, reads the sensors, and corrects the position (heading is not touched).
 * Returns true if at least one sensor corrected the position.
 */
bool wallReset() {
    distReset.setMaxAngle(10); // only trust sensors within 10 degrees of square to the wall
    return distReset.reset() > 0;
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    lift.zero(); // lift must be all the way down when the program starts

    // the default rate is 50. however, if you need to change the rate, you
    // can do the following.
    // lemlib::bufferedStdout().setRate(...);
    // If you use bluetooth or a wired connection, you will want to have a rate of 10ms

    // for more information on how the formatting for the loggers
    // works, refer to the fmtlib docs

    // thread to for brain screen and position logging
    pros::Task screenTask([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // log position telemetry
            // (disabled: it would mix with the PID tuner log on the same serial link)
            // lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            // delay to save resources
            pros::delay(50);
        }
    });
}

/**
 * Runs while the robot is disabled
 */
void disabled() {}

/**
 * runs after initialize if the robot is connected to field control
 */
void competition_initialize() {}

// get a path used for pure pursuit
// this needs to be put outside a function
ASSET(example_txt); // '.' replaced with "_" to make c++ happy

/**
 * Runs during auto
 *
 * This is an example autonomous routine which demonstrates a lot of the features LemLib has to offer
 */
void autonomous() {
    // stream PID telemetry to the PID tuner (tools/pid-tuner). Use 20 over USB, 50 over wireless.
    chassis.startPidLog(20);
    // EXAMPLE: fix x / y against the walls after a motion (waits for the motion to finish first)
    // distReset.reset();             // use every distance sensor that can see a wall
    // distReset.reset({&leftDist});  // use only the left sensor
    // EXAMPLE: raise the lift to 12 inches at speed 100/127 (waits until it gets there)
    // lift.moveTo(12, 100);
    // raise to 6 inches at speed 80 WITHOUT waiting, so the robot can drive at the same time
    // lift.moveTo(6, 80, false);
    // Move to x: 20 and y: 15, and face heading 90. Timeout set to 4000 ms
    chassis.moveToPose(-1, -10, 0, 4000, {.forwards = false});

	chassis.moveToPose(-1, -3, 290, 4000, {.forwards = true});

	chassis.moveToPoint(4, -7,4000, {.forwards = false});

	chassis.swingToHeading(-120, lemlib::DriveSide::RIGHT, 1000);

	chassis.swingToHeading(290, lemlib::DriveSide::RIGHT, 1000);

	chassis.moveToPose(-1, -3, 290, 4000, {.forwards = true});

	 chassis.moveToPose(-1, -10, 0, 4000, {.forwards = false});
    // Move to x: 0 and y: 0 and face heading 270, going backwards. Timeout set to 4000ms
    // cancel the movement after it has traveled 10 inches
    // Turn to face the point x:45, y:-45. Timeout set to 1000
    // dont turn faster than 60 (out of a maximum of 127)
    // Turn to face a direction of 90º. Timeout set to 1000
    // will always be faster than 100 (out of a maximum of 127)
    // also force it to turn clockwise, the long way around
    // Follow the path in path.txt. Lookahead at 15, Timeout set to 4000
    // following the path with the back of the robot (forwards = false)
    // see line 116 to see how to define a path
   
    // wait until the chassis has traveled 10 inches. Otherwise the code directly after
    // the movement will run immediately
    // Unless its another movement, in which case it will wait
}

/**
 * Runs in driver control
 */
void opcontrol() {
    // controller
    // piston states (false = retracted, true = extended)
    bool pistonAOn = false;
    bool pistonDownOn = false;
    // loop to continuously update motors
    while (true) {
        // A toggles piston A: press once to extend, press again to retract
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            pistonAOn = !pistonAOn;
            pistonA.set_value(pistonAOn);
        }
        // down arrow toggles the second piston the same way
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            pistonDownOn = !pistonDownOn;
            pistonDown.set_value(pistonDownOn);
        }

        // get joystick positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        // move the chassis with curvature drive
        chassis.arcade(leftY, rightX);
        // delay to save resources
        pros::delay(10);
    }
}