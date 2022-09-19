#include "main.h"
//#include "tbdMath_lib.hpp"

/****************************************************************************************************************
* 2022 Game field coodinate system setting:
*****************************************************************************************************************/
using namespace pros;

#define WHEEL_CIRCUMFERENCE_CM 31.918
#define ENCODER_CIRCUMFERENCE_CM 21.944

#define ENCODER_X_FROM_CENTRE 2.5
#define ENCODER_Y_FROM_CENTRE -4
// MEASURE WHEN THE ROBOT FACES TO THE Opponent ie. 90 degrees
// ENSURE THAT Y DIFFERENCE IS THE VERTICAL AND X DIFFERENCE IS THE HORIZONTAL IN THIS ORIENTATION
// make either negative according to cartesian coordinates

#define DEBUG_DISPLAY_MASSAGE_OFF 0
#define DEBUG_DISPLAY_MASSAGE_ON 1

// coordinates of centre of robot
#define ROBOT_INITIAL_X 73.5
#define ROBOT_INITIAL_Y 28.5


#define ROBOT_INITIAL_HEADING 90

#define COODINATE_UPDATE_X 1
#define COODINATE_UPDATE_Y 2
#define COODINATE_UPDATE_XY 3
#define COODINATE_UPDATE_INCREMENT 4

#define SELECTION_AUTO 0
#define SELECTION_DRIVE 1

// port assignments //
#define RIGHT_FRONT_DRIVE_MOTOR_PORT 17
#define FRONT_FLYWHEEL_MOTOR_PORT 1
#define RIGHT_BACK_DRIVE_MOTOR_PORT 18
#define LEFT_FRONT_DRIVE_MOTOR_PORT 20
#define BACK_FLYWHEEL_MOTOR_PORT 2
#define LEFT_BACK_DRIVE_MOTOR_PORT 19
#define LEFT_INTAKE_MOTOR_PORT 5
#define RIGHT_INTAKE_MOTOR_PORT 4

#define INERTIAL_SENSOR_PORT 16

#define FRONT_VISION_PORT 15
#define BACK_VISION_PORT 14

#define Y_ENCODER_TOP_PORT 'E'
#define Y_ENCODER_BOTTOM_PORT 'F'

#define PNEUMATIC_BACK_PORT 'B'
#define PNEUMATIC_FRONT_PORT 'A'

#define PNEUMATIC_W_PORT 'C'
#define LIMIT_SWITCH_PORT 'G'
#define TOUCH_SENSOR_PORT 'H'

///////////////////////////////////////////
#define MOVE_FORWARD 1
#define MOVE_BACKWARD -1
#define MOVE_RIGHT 1
#define MOVE_LEFT -1

#define ONE_WHEEL_TURN_FORWARD 2
#define ONE_WHEEL_TURN_BACKWARD 3
#define TWO_WHEEL_TURN_FORWARD 2
#define TWO_WHEEL_TURN_BACKWARD 3
#define ON_SPOT_TURN 1

#define COUNTER_CLOCKWISE -1
#define CLOCKWISE 1
#define TURN_SMALLEST_ANGLE 0

#define FRONT_VISION_X_MIDDLE 158
#define BACK_VISION_X_MIDDLE 158

#define DETECT_NO_GOAL 0
#define DETECT_RED_GOAL_SIG 1
#define DETECT_BLUE_GOAL_SIG 2
#define DETECT_YELLOW_GOAL_SIG 3

//#define ARM_NOT_HOLDING_POSITION 0
#define ARM_HOLDING_POSITION 1
#define ARM_NOT_HOLDING_POSITION 2


/*********************************************************
* ARM related definitions
/*********************************************************/

#define PRESS_BRIDGE 370 //380
#define RELEASE_BRIDGE 550  //740
#define MAX_TOP 1000
#define CARRY_GOAL 250

struct Hardware
{
    pros::Motor leftFrontMotorLib;
    pros::Motor leftBackMotorLib;
    pros::Motor leftMidMotorLib;
    pros::Motor rightFrontMotorLib;
    pros::Motor rightBackMotorLib;
    pros::Motor rightMidMotorLib;
    pros::Motor intakeMotorLib;
    pros::Motor armMotorLib;
    pros::ADIDigitalOut frontPistonLib;
    pros::ADIDigitalOut backPistonLib;
    pros::Imu inertialSensorLib;
    pros::ADIEncoder Y_encoderLib;
};



extern int sys_display_info_terminal;

// motor declarations //
extern pros::Motor left_front_motor;
extern pros::Motor right_front_motor;
extern pros::Motor front_flywheel_motor;
extern pros::Motor back_flywheel_motor;
extern pros::Motor left_back_motor;
extern pros::Motor right_back_motor;
extern pros::Motor left_intake_motor;
extern pros::Motor right_intake_motor;
extern pros::ADIDigitalOut back_piston;
extern pros::ADIDigitalOut front_piston;
extern pros::ADIDigitalOut w_piston;

extern pros::Imu inertial_sensor;
extern pros::ADIPort touch_sensor;
extern pros::ADIDigitalIn limit_switch;

extern pros::ADIEncoder Y_encoder;

extern pros::Controller master;

