#include "main.h"
#include "tbdConfiguration.hpp"
#define PRE 2
#define CATCH 1
#define RELEASE 0

#define ON 1
#define OFF -1

using namespace pros;

Point curPos;
double distance;
double angle;
double currentInertia;

void print_encoder()
{
	double enc = 0;
	//sys_initial_robot_heading = 90;

	//goStraightCmPID_lib(20, 90, 127, MOVE_FORWARD, 2, 0, 2, 0.3, 0, 5, 1000, 1, hardwareParameter);


	while(true)
	{
		enc = Y_encoder.get_value();
		pros::lcd::print(1, "encoder = %.1f", enc);
		//std::cout << "encoder: " << enc << std::endl;

		delay(50);

	}
}

void print_intertia()
{
	double intertia = 0;
	//sys_initial_robot_heading = 90;

	//goStraightCmPID_lib(20, 90, 127, MOVE_FORWARD, 2, 0, 2, 0.3, 0, 5, 1000, 1, hardwareParameter);


	while(true)
	{
		intertia = inertial_sensor.get_heading();
		pros::lcd::print(1, "interta = %.1f", intertia);
		//std::cout << "encoder: " << enc << std::endl;

		delay(50);

	}	
}

void red_right () {
	sys_initial_robot_heading = 90;
	long startingTime = pros::millis();

	//goStraightCmPID_lib(50, 90, 127, MOVE_FORWARD, 5, 0, 5, 0.35, 0, 4, 10000, 1, hardwareParameter);
	turnDegreesPID_lib(90, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 1.6, 0, -1, 5000, 3, hardwareParameter);
}

void autonomous()
{
    left_front_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
	left_back_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
	right_front_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
	right_back_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);

	left_back_motor.set_zero_position(0.0);
	left_front_motor.set_zero_position(0.0);
	right_back_motor.set_zero_position(0.0);
	right_front_motor.set_zero_position(0.0);

	sys_initial_to_auton_drifting = hardwareParameter.inertialSensorLib.get_rotation();

	//print_encoder();
	//print_intertia();
	red_right ();
	

	waitForTouch();

}
