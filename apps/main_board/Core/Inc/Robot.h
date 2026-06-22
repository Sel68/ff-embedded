#ifndef ROBOT_H
#define ROBOT_H

#include "Motor.h"
#include "KickerBoard.h"
#include "Sensors.h"

enum RobotState { IDLE = 0, MOVING = 1, KICKING = 2 };

class Robot {
 public:
  void Init();
  void ControlLoop();  // main exec loop

 private:
  Motor motor;
  KickerBoard kicker;
  Sensors sensors;

  RobotState current_state;
  float x, y, theta;

  void UpdateOdometry();
  void ProcessState();  // paremetrized if logic is more than just RobotState
};

#endif