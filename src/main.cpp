
#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/misc.h"


// --- Device Declarations ---
	
	// Controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

	//Motor Groups
pros::MotorGroup leftMotors({-1, -2}, pros::MotorGearset::blue);  // rightMotors all reversed
pros::MotorGroup rightMotors({3, 4}, pros::MotorGearset::blue); // leftMotors no reverse

	//Motors
pros::Motor intake(5); // right intake motor port 5
pros::Motor roller(8); //  roller motor port 8
pros::Motor conveyor_bot(6);
pros::Motor conveyor_top(-7);


//Pneumatics
pros::adi::Pneumatics intake_A('A', true); // pneumatics object
pros::adi::Pneumatics intake_B('B', true); // pneumatics object



	// Inertial Sensor on port 10
pros::Imu imu(11); // inertial sensor port 10

	// tracking wheels
	// horizontal tracking wheel encoder. Rotation sensor, port 20, not reversed
//pros::Rotation horizontalEnc(20);
	// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
//pros::Rotation verticalEnc(-11);
	// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
//lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_275, -5.75);
	// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
//lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_275, -2.5);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              12.6, // 12 inch track width (distance between left and right wheels. NEED REMEASUREMENT) 
                              lemlib::Omniwheel::OLD_325, // using old 3.25" omnis
                              360, // drivetrain rpm is 360
                              10 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(18, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            20, // derivative gain (kD)
                                            0, // anti windup
                                            0, // small error range, in inches
                                            0, // small error range timeout, in milliseconds
                                            0, // large error range, in inches
                                            0, // large error range timeout, in milliseconds
                                            0 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(2.35, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             20, // derivative gain (kD)
                                             0, // anti windup
                                             0, // small error range, in degrees
                                             0, // small error range timeout, in milliseconds
                                             0, // large error range, in degrees
                                             0, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);

// sensors for odometry
lemlib::OdomSensors sensors(nullptr, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                           	nullptr, // horizontal tracking wheel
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
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors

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
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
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
	chassis.setPose({0, 0, 0}); // reset the robot position to 0, 0, 0
    chassis.moveToPoint(0, 28.5, 1500, {.maxSpeed=80}, true);
    chassis.turnToHeading(90, 500);
   
    chassis.moveToPoint(8.8, 28.5, 1500, {.maxSpeed=80}, false);
        intake_A.retract();
        intake_B.retract();    
        intake.move(127); // run intake forward asynchronously
        conveyor_bot.move(127); // run conveyor forward asynchronously
    //pros::delay (500); // wait for 2 seconds while intake and conveyor runs
        intake.move(0); // stop intake
        conveyor_bot.move(0); // stop conveyor
        conveyor_top.move(0);

    chassis.moveToPoint(-13.8, 30.0, 1500, {.forwards = false, .maxSpeed=80}, false);
        intake_A.extend();
        intake_B.extend();
        conveyor_top.move(127);
        conveyor_bot.move(127); // run conveyor forward asynchronously
    //pros::delay (500); // wait for 2 seconds while intake and conveyor runs
        conveyor_bot.move(0); // stop conveyor
        conveyor_top.move(0);

    //chassis.swingToPoint(-10.64, 18.64, DriveSide::RIGHT, 1500, {.maxSpeed=40}, false); //theta 217.28
    chassis.swingToHeading(232, DriveSide::RIGHT, 1500, {.maxSpeed=50});
    
        intake.move(127); // run intake forward asynchronously
        conveyor_bot.move(127); // run conveyor forward asynchronously
        //pros::delay (500); // wait for 500 milliseconds while intake and conveyor runs
        intake.move(-127); // stop intake
        conveyor_bot.move(-127); // stop conveyor   
        conveyor_top.move(-127);
        //pros::delay (2000); // wait for 2 seconds while intake and conveyor runs
        intake.move(0); // stop intake
        conveyor_bot.move(0); // stop conveyor
        conveyor_top.move(0);   
    
    chassis.moveToPoint(-21.2,10.16, 1500, {.maxSpeed=60}, false);
        intake.move(127);
        conveyor_bot.move(127);
    pros::delay(1000);
        intake.move(0);
        conveyor_bot.move(0);
    chassis.moveToPose(-36.5,-2.5, 228.0, 1500, {.maxSpeed=60}, true);
        intake.move(-127); // run intake forward asynchronously
        conveyor_bot.move(-127); // run conveyor forward asynchronously
    pros::delay(1000); // wait for 1 second while intake and conveyor runs
        intake.move(0); // stop intake
        conveyor_bot.move(0); // stop conveyor
}



// --- Driver --- 
void opcontrol() {
	pros::Controller master(pros::E_CONTROLLER_MASTER);

	while (true) {
		
		// Tank drive: left and right sticks control each side independently
		int left_speed = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int right_speed = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

		leftMotors.move(left_speed); // set left motors to left stick value
		rightMotors.move(right_speed); // set right motors to right stick value

		// intake control
		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) { // R1 - Intake forward
			intake.move(127); // run intake motor forward
            conveyor_bot.move(127); // run conveyor forward
            conveyor_top.move(127);
		} else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) { // R2 - Intake backward
			intake.move(-127); // run intake motor backward
            conveyor_bot.move(-127); // run conveyor backward
            conveyor_top.move(-127);
		} else { // no button pressed - stop all motors in chain
			intake.move(0); // stop intake motor
            conveyor_bot.move(0); // stop conveyor
            conveyor_top.move(0);

		}
		// conveyor control
        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) { // L1 - Conveyor forward
            roller.move(127); // run roller forward

        } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) { // L2 - Conveyor backward
            roller.move(-127); // run roller backward

        } else { // no button pressed - stop conveyor
            roller.move(0); // stop roller
        }

       
        //pneumatics control
        //bool flagState = false; // flag to track state
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            //if (flagState == false) {
            intake_A.retract();
            intake_B.retract();
           //flagState = true;
        }

        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            intake_A.extend();
            intake_B.extend();
        
        }
		pros::delay(20); // small delay to prevent overload/overheating
		
	}
}