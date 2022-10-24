#include "../include/main.h"
#include "tbdConfiguration.hpp"
using namespace pros;

//          VARIABLES          //

// motor readings //
float controllerAnalogLeftY;
float controllerAnalogRightY;

// drivetrain
bool upButtonState = false;
int drivetrainState = 0;

// intake
bool AButtonState = false;
bool XButtonState = false;
int intakeState = 0;

// flywheel
bool L1ButtonState = false;
bool R1ButtonState = false;
int flywheelState = 0;

// indexer piston
int indexPistonState = 1;
bool L2ButtonState = false;

// angle piston
int anglePistonState = 1;
bool R2ButtonState = false;

// endgame piston
int endgamePistonState = 1;
bool YButtonState = false;

void drive_control_fn(void* param){
  while (true) {
  
    if(master.get_digital(DIGITAL_UP)){
      if(upButtonState == false && drivetrainState == 0){
        upButtonState = true;
        drivetrainState = 1;
        left_front_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
        left_back_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
        //left_mid_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
        right_front_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
        right_back_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
        //right_mid_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);*/
      }
      else if(upButtonState == false && drivetrainState == 1){
        upButtonState = true;
        drivetrainState = 0;
        left_front_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
        left_back_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
        //left_mid_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
        right_front_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
        right_back_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
        //right_mid_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);*/
      }
    }
    else{
      upButtonState = false;

    }

    if (fabs(master.get_analog(ANALOG_LEFT_Y)) > 10 || fabs(master.get_analog(ANALOG_RIGHT_Y)) > 10) {
      left_front_motor.move(master.get_analog(ANALOG_LEFT_Y));
      //left_mid_motor.move(master.get_analog(ANALOG_LEFT_Y));
      left_back_motor.move(master.get_analog(ANALOG_LEFT_Y));
      right_front_motor.move(master.get_analog(ANALOG_RIGHT_Y));
      //right_mid_motor.move(master.get_analog(ANALOG_RIGHT_Y));
      right_back_motor.move(master.get_analog(ANALOG_RIGHT_Y));
    
    }
    else{

      left_front_motor.move(0);
      //left_mid_motor.move(0);
      left_back_motor.move(0);
      right_front_motor.move(0);
      //right_mid_motor.move(0);
      right_back_motor.move(0);
    }

      delay(5);
    }
}

void intake_control_fn(void* param) {
  while (true) {
    // spin intake forwards //
    if(master.get_digital(DIGITAL_A)){
      if((intakeState == 0 || intakeState == 2) && AButtonState == false){
        AButtonState = true;
        intakeState = 1;
        back_intake_motor.move(127);
        front_intake_motor.move(127);
      }
    }
    if(master.get_digital(DIGITAL_A)){
      if(intakeState == 1 && AButtonState == false){
        AButtonState = true;
        intakeState = 0;
        front_intake_motor.move(0);
        back_intake_motor.move(0);      
        }
    }
    // spin intake backwards //
    if(master.get_digital(DIGITAL_X)){
      if((intakeState == 0 || intakeState == 1) && XButtonState == false){
        XButtonState = true;
        intakeState = 2;
        front_intake_motor.move(-127);
        back_intake_motor.move(-127);
      }
    }
    if(master.get_digital(DIGITAL_X)){
      if(intakeState == 2 && XButtonState == false){
        XButtonState = true;
        intakeState = 0;
        front_intake_motor.move(0);
        back_intake_motor.move(0);
      }
    }
    if (!master.get_digital(DIGITAL_A) && !master.get_digital(DIGITAL_X)){
      XButtonState = false;
      AButtonState = false;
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
        front_flywheel_motor.move(125);
        back_flywheel_motor.move(125);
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
        front_flywheel_motor.move(90);
        back_flywheel_motor.move(90);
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

// indexer control
void indexer_piston_control_fn(void* param){
  while (true){
    if(master.get_digital(DIGITAL_L2)){
      if(L2ButtonState == false && indexPistonState == 0){
        L2ButtonState = true;
        indexPistonState = 1;
        indexer_piston.set_value(true);
      }
      if(L2ButtonState == false && indexPistonState == 1){
        L2ButtonState = true;
        indexPistonState = 0;
        indexer_piston.set_value(false);
      }
    } else {
      L2ButtonState = false;
    }
    delay(10);
  }
}

// angle control
void angle_piston_control_fn(void* param){
  while (true){
    if(master.get_digital(DIGITAL_R2)){
      if(R2ButtonState == false && anglePistonState == 0){
        R2ButtonState = true;
        anglePistonState = 1;
        angle_piston.set_value(true);
      }
      if(R2ButtonState == false && anglePistonState == 1){
        R2ButtonState = true;
        anglePistonState = 0;
        angle_piston.set_value(false);
      }
    } else {
      R2ButtonState = false;
    }
    delay(10);
  }
}

// endgame control
void endgame_piston_control_fn(void* param){
  while (true){
    if(master.get_digital(DIGITAL_Y)){
      if(YButtonState == false && endgamePistonState == 0){
        YButtonState = true;
        endgamePistonState = 1;
        endgame_piston.set_value(true);
      }
      if(YButtonState == false && endgamePistonState == 1){
        YButtonState = true;
        endgamePistonState = 0;
        endgame_piston.set_value(false);
      }
    } else {
      YButtonState = false;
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
  //Task arm(arm_control_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "arm control");
  Task intake(intake_control_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "intake control");
  Task flywheel(flywheel_control_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "flywheel control");
  Task index_piston(indexer_piston_control_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "indexer piston control");
  Task angle_piston(angle_piston_control_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "angle piston control");
  Task endgame_piston(endgame_piston_control_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "endgame piston control");

  //Task front_piston(front_piston_fn, (void*) "PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "front piston control");
  //Task back_piston(back_piston_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "front piston control");
  //Task shield_piston(auton_sheild_fn, (void*) "PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "shield piston control");

  while(true){
    //lcd::print(2, "RF:%.1f-RM:%.1f-RB:%.1f", right_front_motor.get_temperature(), right_mid_motor.get_temperature(), right_back_motor.get_temperature());
    //lcd::print(3, "LF:%.1f-LM:%.1f-LB:%.1f", left_front_motor.get_temperature(), left_mid_motor.get_temperature(), left_back_motor.get_temperature());
    delay(50);
  }
}
