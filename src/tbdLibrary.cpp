#include "main.h"
#include "tbdConfiguration.hpp"

using namespace pros;

#define VISION_GUIDE 1
#define INERTIAL_GUIDE 2

int sys_display_info_terminal = DEBUG_DISPLAY_MASSAGE_OFF;


// motor definitions //
pros::Motor left_front_motor(LEFT_FRONT_DRIVE_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, false, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor front_flywheel_motor(FRONT_FLYWHEEL_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, false, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor left_back_motor(LEFT_BACK_DRIVE_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, false, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor right_front_motor(RIGHT_FRONT_DRIVE_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, true, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor back_flywheel_motor(BACK_FLYWHEEL_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, true, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor right_back_motor(RIGHT_BACK_DRIVE_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, true, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor front_intake_motor(FRONT_INTAKE_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, false, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor back_intake_motor(BACK_INTAKE_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, false, pros::E_MOTOR_ENCODER_DEGREES);

pros::Imu inertial_sensor(INERTIAL_SENSOR_PORT);
pros::ADIDigitalOut back_piston(PNEUMATIC_BACK_PORT);

pros::ADIDigitalOut front_piston(PNEUMATIC_FRONT_PORT);
pros::ADIDigitalOut w_piston(PNEUMATIC_W_PORT);

pros::ADIEncoder Y_encoder(Y_ENCODER_TOP_PORT, Y_ENCODER_BOTTOM_PORT, true);
pros::ADIPort touch_sensor(TOUCH_SENSOR_PORT, E_ADI_ANALOG_IN);
////

pros::ADIDigitalIn limit_switch(LIMIT_SWITCH_PORT);

pros::Controller master(CONTROLLER_MASTER);
pros::Vision front_vision (FRONT_VISION_PORT);
pros::Vision back_vision (BACK_VISION_PORT);

// This variable defines the drifting angle during the period
// after Inertial sensor reset in Initialization() and before the starting of auton.

void waitForTouch()
{
  while (true) {
    if (touch_sensor.get_value() <= 30) {
      break;
    }
    pros::delay(10);
  }
}


