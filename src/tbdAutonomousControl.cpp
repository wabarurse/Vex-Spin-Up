#include "main.h"
#include "tbdConfiguration.hpp"

void red_left_FINALS () {
	sys_initial_robot_heading = 90;
	goStraightCmPID_lib(50, 90, 50, MOVE_FORWARD, 5, 0, 0, 0.75, 0, 5, 5000, 1, hardwareParameter);
	delay(100);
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
	front_intake_motor.set_zero_position(0.0);
	back_intake_motor.set_zero_position(0.0);

	sys_initial_to_auton_drifting = hardwareParameter.inertialSensorLib.get_rotation();

	red_left_FINALS ();
}
