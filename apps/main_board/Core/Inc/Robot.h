#ifndef ROBOT_H
#define ROBOT_H

#include "EncodingDecoding.h"
#include "KickerBoard.h"
#include "Motor.h"
#include "Radio.h"
#include "Sensors.h"
#include "dribbler.h"

enum RobotState { IDLE = 0, MOVING = 1, KICKING = 2 };

class Robot {
 public:
  void Init();
  void ControlLoop();  // main exec loop

  void ReceiveCommand(const RobotCommandMsg& cmd);
  RobotResponseMsg GetResponse() const;
  RobotCommandMsg GetCommand() const { return robot_command; }

  void chargeKicker();
  void stopChargeKicker();
  bool IsKickerReady();
  void TriggerKick(float power);
  void TriggerChip(float power);

  Radio radio;
  Sensors sensors;
  Motor motor;
  Dribbler dribbler;

 private:
  KickerBoard kicker;

  RobotState current_state;
  float x, y, theta;

  RobotCommandMsg robot_command;
  RobotResponseMsg robot_response;

  void UpdateOdometry();
  void ProcessState();  // paremetrized if logic is more than just RobotState
};

#endif  // ROBOT_H