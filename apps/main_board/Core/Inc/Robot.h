#ifndef ROBOT_H
#define ROBOT_H

#include "ColorSensor.h"
#include "EncodingDecoding.h"
#include "IrSensor.h"
#include "KickerBoard.h"
#include "Magnetometer.h"
#include "Radio.h"
#include "RobotMotors.h"
#include "TaskManager.h"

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
  bool UpdateKickerChargeTimer();
  bool IsKickerReady();
  void TriggerKick(float target_velocity);
  void TriggerChip(float power);

  float GetKickerVoltage();
  float GetKickerTemperature();

  Radio radio;
  Motors motor;
  IMU imu;
  IrSensor ir_sensor;
  MAG mag;
  ColorSensor color_sensor;
  int drib = 0;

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