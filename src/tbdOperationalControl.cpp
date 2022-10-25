#include "../include/main.h"
#include "tbdConfiguration.hpp"
using namespace pros;
using namespace lcd;

//          VARIABLES          //

// motor readings //
float controllerAnalogLeftY;
float controllerAnalogRightY;

// drivetrain
bool upButtonState = false;
int drivetrainState = 0;

// intake
struct {
  bool AButtonState = false;
  bool XButtonState = false;
  int intakeState = 0;
} intakeControl;

// flywheel
bool L1ButtonState = false;
bool R1ButtonState = false;
int flywheelState = 0;

// indexer piston
bool L2ButtonState = false;

// endgame piston
int endgamePistonState = 0;
bool YButtonState = false;

// angle piston
int anglePistonState = 0;
bool BButtonState = false;

// flywheel speed

//int frontFlywheelSpeed = front_flywheel_motor.move(125);

//          HELPER FUNCTIONS          //

void op_set_drive_motor_speed(float left_speed, float right_speed) {
  left_front_motor.move(left_speed);
  left_back_motor.move(left_speed);
  right_front_motor.move(right_speed);
  right_back_motor.move(right_speed);
}

//          OP CONTROL FUNCTIONS         //

void drive_control_fn(void* param)
{
  while (true) {

    if (fabs(master.get_analog(ANALOG_LEFT_Y)) > 10 || fabs(master.get_analog(ANALOG_RIGHT_Y)) > 10) {
      op_set_drive_motor_speed(master.get_analog(ANALOG_LEFT_Y), master.get_analog(ANALOG_RIGHT_Y));
    }
    else{
      op_set_drive_motor_speed(0, 0);
    }
    delay(5);
  }
}

void intake_control_fn(void* param) 
{
  while (true) {
    // spin intake forwards //
    if(master.get_digital(DIGITAL_A)) {
      if((intakeControl.intakeState == 0 || intakeControl.intakeState == 2) && intakeControl.AButtonState == false){
        intakeControl = {true, false, 1};
        back_intake_motor.move(127);
        front_intake_motor.move(127);
      }
    }
    if(master.get_digital(DIGITAL_A)){
      if(intakeControl.intakeState == 1 && intakeControl.AButtonState == false){
        intakeControl = {true, false, 0};
        front_intake_motor.move(0);
        back_intake_motor.move(0);      
        }
    }
    // spin intake backwards //
    if(master.get_digital(DIGITAL_X)){
      if((intakeControl.intakeState == 0 || intakeControl.intakeState == 1) && intakeControl.XButtonState == false){
        intakeControl = {false, true, 2};
        front_intake_motor.move(-127);
        back_intake_motor.move(-127);
      }
    }
    if(master.get_digital(DIGITAL_X)){
      if(intakeControl.intakeState == 2 && intakeControl.XButtonState == false){
        intakeControl = {false, true, 0};
        front_intake_motor.move(0);
        back_intake_motor.move(0);
      }
    }
    if (!master.get_digital(DIGITAL_A) && !master.get_digital(DIGITAL_X)){
      intakeControl = {false, false, intakeControl.intakeState};
    }
    delay(10);
  }
}

void flywheel_control_fn(void* param) {
  while (true) {
    // spin flywheel at full speed //
    if(master.get_digital(DIGITAL_L1)){
      if((flywheelState == 0 || flywheelState == 2) && L1ButtonState == false){
        L1ButtonState = true;
        flywheelState = 1;
        front_flywheel_motor.move(120);
        back_flywheel_motor.move(120);
      }
    }
    if(master.get_digital(DIGITAL_L1)){
      if(flywheelState == 1 && L1ButtonState == false){
        L1ButtonState = true;
        flywheelState = 0;
        front_flywheel_motor.move(0);
        back_flywheel_motor.move(0);      
        }
    }
    // spin flywheel slow //
    if(master.get_digital(DIGITAL_R1)){
      if((flywheelState == 0 || flywheelState == 1) && R1ButtonState == false){
        R1ButtonState = true;
        flywheelState = 2;
        front_flywheel_motor.move(100);
        back_flywheel_motor.move(100);
      }
    }
    if(master.get_digital(DIGITAL_R1)){
      if(flywheelState == 2 && R1ButtonState == false){
        R1ButtonState = true;
        flywheelState = 0;
        front_flywheel_motor.move(0);
        back_flywheel_motor.move(0);
      }
    }
    if (!master.get_digital(DIGITAL_L1) && !master.get_digital(DIGITAL_R1)){
      R1ButtonState = false;
      L1ButtonState = false;
    }
    delay(10);
  }
}

void indexer_piston_control_fn(void* param){
  while (true){
    if(master.get_digital(DIGITAL_L2)){
      if(L2ButtonState == false){
        L2ButtonState = true;
        indexer_piston.set_value(true);
        delay(100);
        indexer_piston.set_value(false);
      } else {
      L2ButtonState = false;
      }
    }
    delay(10);
  }
}

void angle_piston_control_fn(void* param){
  while (true){
    if(master.get_digital(DIGITAL_B)){
      if(BButtonState == false && anglePistonState == 0){
        BButtonState = true;
        anglePistonState = 1;
        angle_piston.set_value(true);
      } if(BButtonState == false && anglePistonState == 1){
        BButtonState = true;
        anglePistonState = 0;
        angle_piston.set_value(false);
      }
    } else {
      BButtonState = false;
    }
    delay(10);
  }
}

void endgame_piston_control_fn(void* param){
  while (true){
    if(master.get_digital(DIGITAL_Y)){
      if(YButtonState == false && endgamePistonState == 0){
        YButtonState = true;
        endgamePistonState = 1;
        endgame_piston.set_value(true);
      } /*if(YButtonState == false && endgamePistonState == 1){
        YButtonState = true;
        endgamePistonState = 0;
        endgame_piston.set_value(false);
      } */else {
        YButtonState = false;
      }
    }
    delay(10);
  }
}


void opcontrol() {
  left_front_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
  left_back_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
  right_front_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
  right_back_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);

  Task drive(drive_control_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "drive control");
  Task intake(intake_control_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "intake control");
  Task flywheel(flywheel_control_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "flywheel control");
  Task index_piston(indexer_piston_control_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "indexer piston control");
  Task endgame_piston(endgame_piston_control_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "endgame piston control");
  Task angle_piston(angle_piston_control_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "angle piston control");

  while(true){
    print(2, "RF: %.1f-RB: %.1f", right_front_motor.get_temperature(), right_back_motor.get_temperature());
    print(3, "LF:%.1f-LB:%.1f", left_front_motor.get_temperature(), left_back_motor.get_temperature());
    print(4, "FrontFly:%.1f-BackFly:%.1f", front_flywheel_motor.get_temperature(), back_flywheel_motor.get_temperature());
    delay(50);
  }
}