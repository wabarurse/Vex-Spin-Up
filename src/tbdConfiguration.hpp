#include "main.h"
#include "pros/vision.hpp"
#include "tbdMathLib.hpp"

/****************************************************************************************************************
* 2022 Game field coodinate system setting:
*****************************************************************************************************************/
using namespace pros; 

#define WHEEL_CIRCUMFERENCE_CM 31.918
#define ENCODER_CIRCUMFERENCE_CM 21.944

#define ENCODER_X_FROM_CENTRE 2.5
#define ENCODER_Y_FROM_CENTRE -4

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
#define FRONT_FLYWHEEL_MOTOR_PORT 6
#define RIGHT_BACK_DRIVE_MOTOR_PORT 18
#define LEFT_FRONT_DRIVE_MOTOR_PORT 20
#define BACK_FLYWHEEL_MOTOR_PORT 7
#define LEFT_BACK_DRIVE_MOTOR_PORT 19
#define FRONT_INTAKE_MOTOR_PORT 12
#define BACK_INTAKE_MOTOR_PORT 10

#define INERTIAL_SENSOR_PORT 9

#define FRONT_VISION_PORT 3
#define BACK_VISION_PORT 15

#define Y_ENCODER_TOP_PORT 'A'
#define Y_ENCODER_BOTTOM_PORT 'B'

#define INDEXER_PNEUMATIC_PORT 'G'
#define ANGLE_PNEUMATIC_PORT 'H'
#define ENDGAME_PNEUMATIC_PORT 'F'

#define PNEUMATIC_W_PORT '-'
#define LIMIT_SWITCH_PORT '-'
#define TOUCH_SENSOR_PORT '-'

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
    pros::Motor leftBackMotorLib;
    pros::Motor leftFrontMotorLib;
    pros::Motor rightFrontMotorLib;
    pros::Motor rightBackMotorLib;
    pros::Motor backintakeMotorLib;
    pros::Motor frontintakeMotorLib;
    pros::Motor backflywheelMotorLib;
    pros::Motor frontflywheelMotorLib;
    pros::ADIDigitalOut indexerPistonLib;
    pros::ADIDigitalOut anglePistonLib;
    pros::ADIDigitalOut endgamePistonLib;
    pros::Vision frontVisionLib;
    pros::Imu inertialSensorLib;
    pros::ADIEncoder Y_encoderLib;
};

extern Hardware hardwareParameter;

extern double sys_initial_to_auton_drifting;
extern double sys_initial_robot_heading;
extern double motion_initial_angle; 

//Intake Action
typedef struct
{
    int motorPower;
    long startingDelay_ms;
    long lastingTime_ms;
    int endPower;
    int runTimes;
} IntakeAction;

extern void intake_set_fn(void *param);

extern IntakeAction intakeAction_1;
extern IntakeAction intakeAction_2;
extern IntakeAction intakeAction_3;
extern int cmd_intake_run;
extern bool intakeBreak;


//Flywheel Action

typedef struct
{
    int motorPower;
    long startingDelay_ms;
    long lastingTime_ms;
    int endPower;
    int runTimes;
} FlywheelAction;

extern void flywheel_set_fn(void *param);

extern FlywheelAction flywheelAction_1;
extern FlywheelAction flywheelAction_2;
extern FlywheelAction flywheelAction_3;
extern int cmd_flywheel_run;
extern bool flywheelBreak;


typedef struct {
  // Object signature
  int signature;
  // left boundary coordinate of the object
  int left_coord;
  // top boundary coordinate of the object
  int top_coord;
  // width of the object
  int width;
  // height of the object
  int height;
  // coordinates of the middle of the object (computed from the values above)
  int x_middle_coord;
  int y_middle_coord;
} detected_vision_goal_lib;


extern int sys_display_info_terminal;

// motor declarations //
extern pros::Motor left_front_motor;
extern pros::Motor right_front_motor;
extern pros::Motor left_back_motor;
extern pros::Motor right_back_motor;
extern pros::Motor front_flywheel_motor;
extern pros::Motor back_flywheel_motor;
extern pros::Motor front_intake_motor;
extern pros::Motor back_intake_motor;
extern pros::ADIDigitalOut indexer_piston;
extern pros::Vision front_vision;
extern pros::ADIDigitalOut endgame_piston;
extern pros::ADIDigitalOut angle_piston;
//extern pros::ADIDigitalOut w_piston;

extern pros::Imu inertial_sensor;

extern pros::ADIPort touch_sensor;
extern pros::ADIDigitalIn limit_switch;

extern pros::ADIEncoder Y_encoder;

extern pros::Controller master;

void waitForTouch();

double convert_target_to_relative_angle_lib(double currentRelativeHeading, double targetHeading);

void goStraightCmPID_lib(double cmDistance, double robotHeadingLib, int maxSpeed, int robotDirection, double headingKP, 
                        double headingKI, double headingKD, double distanceKP, double distanceKI, double distanceKD, 
                        long timeoutMili, int exitConditionExpectedPasses, Hardware robot);

void turnDegreesPID_lib(double targetHeadingLib, double turnType, long maxPower, int turnDirection, double headingKP, double headingKI, double headingKD, long timeoutMili, int exitConditionExpectedPasses, Hardware config);

void twoWheelTurnDegreesPID(double targetHeadingLib, double turnType, double smallerPower, double largerPower, int turnDirection, double headingKP,
                            double headingKI, double headingKD, long timeoutMili, int exitConditionExpectedPasses, Hardware config);

double get_robot_heading_radians_lib(Hardware robot);
double get_robot_heading_lib(Hardware robot);


void update_coordinate(Point p);
void update_Coodinate(int updateType, double pos);
void update_coordinate(int updateType, double xPos, double yPos);



Point get_coordinate();

void odometry_fn(void *param);

void infoPrint_fn(void *param);

void goStraightCm_Front_Vision(double cmDistance, double robotInertialHeadingLib, int maxSpeed,
                         int goal_color_signature, Vision vision_sensor,
                         double headingKP, double headingKI, double headingKD,
                         double distanceKP, double distanceKI, double distanceKD,
                         double visionKP, double visionKI, double visionKD,
                         long timeoutMili, int exitConditionExpectedPasses, Hardware robot);

void goStraightCm_Back_Vision(double cmDistance, double robotInertialHeadingLib, int maxSpeed,
                         int goal_color_signature, Vision vision_sensor,
                         double headingKP, double headingKI, double headingKD,
                         double distanceKP, double distanceKI, double distanceKD,
                         double visionKP, double visionKI, double visionKD,
                         long timeoutMili, int exitConditionExpectedPasses, Hardware robot);

void search_Goal_Back_Vision(int maxSpeed, int searchDirection, double maxSearchintAngle,
                      double goal_min_width, int goal_color_signature, pros::Vision vision_sensor,
                      double visionKP, double visionKI, double visionKD,
                      double inertialKP, double inertialKI, double inertialKD,
                      long timeoutMili, int exitConditionExpectedPasses, Hardware robot);

void display_vision_error(int line, std::string msg);



void new_goStraightCm_Front_Vision(double cmDistance, double robotInertialHeadingLib, int maxSpeed,
                                   int goal_color_signature, Vision vision_sensor,
                                   double headingKP, double headingKI, double headingKD,
                                   double distanceKP, double distanceKI, double distanceKD,
                                   double visionKP, double visionKI, double visionKD,
                                   long timeoutMili, int exitConditionExpectedPasses, Hardware robot);


double get_distance_back_vision(Vision vision_sensor, int goal_color_signature,
	                              long samplingNumber, long sensingTimeInterval_Millis,
															  int min_width, long timeoutMillis);
                                
double get_distance_front_vision(Vision vision_sensor, int goal_color_signature,
	                              long samplingNumber, long sensingTimeInterval_Millis,
															  int min_width, long timeoutMillis);


void balance_bridge_PID_lib(int maxPower, double target_pitch, double balance_KP, double balance_KI, double balance_KD,
                            long timeoutMili, int exitConditionExpectedPasses, Hardware robot);

void goStraightCmPID_lib_limit_switch(double cmDistance, double robotHeadingLib, int maxPower, int robotDirection, double headingKP,
                         double headingKI, double headingKD, double distanceKP, double distanceKI, double distanceKD,
                         long timeoutMili, int exitConditionExpectedPasses, Hardware robot);

void goStraightCm_Front_Vision_limit_switch(double cmDistance, double robotInertialHeadingLib, int maxSpeed,
                               int goal_color_signature, Vision vision_sensor,
                               double headingKP, double headingKI, double headingKD,
                               double distanceKP, double distanceKI, double distanceKD,
                               double visionKP, double visionKI, double visionKD,
                               long timeoutMili, int exitConditionExpectedPasses, Hardware robot);


detected_vision_goal_lib get_goal_object_front_vision(int goal_color_signature);

bool is_limit_switch_pressed();

void op_set_drive_motor_speed(float left_speed, float right_speed);

typedef struct
{
  double targetHeadingLib;
  double turnType;
  long maxPower;
  int turnDirection;
  double headingKP;
  double headingKI;
  double headingKD;
  long timeoutMili;
  int exitConditionExpectedPasses;
} turnDegreesPID_cmd_struct;

extern turnDegreesPID_cmd_struct turnDegreesPID_Parameter;

void background_execution_turnDegreesPID_lib(void* param);
//bool is_limit_switch_pressed();
//void get_middle(int i);

    