#include "main.h"
#include "tbdConfiguration.hpp"

using namespace pros;
using namespace lcd;

Task intake_set(intake_set_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "intake set");
Task flywheel_set(flywheel_set_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "flywheel set");


void initialize()
{
    print(1, "HELLO!");

    left_front_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
    left_back_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
    right_front_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
    right_back_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);

    left_front_motor.tare_position();
    left_back_motor.tare_position();
    right_front_motor.tare_position();
    right_back_motor.tare_position();

    left_front_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    left_back_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    right_front_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    right_back_motor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);

    Y_encoder.reset();

    inertial_sensor.reset();
	pros::lcd::initialize();
	delay(500);
	print(0, "         ----16868K----");
	print(1, "Inertial sensor initializing......");
	delay(2500);
}


void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}
