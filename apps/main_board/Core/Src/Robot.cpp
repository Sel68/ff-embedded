#include "Robot.h"

void Robot::Init() { kicker.Init(); }

void Robot::ReceiveCommand(const RobotCommandMsg& cmd) {
  // store the received command
  robot_command = cmd;
  this->drib = robot_command.dribbler;
  motor.SetBodyVelocity(robot_command.vx, robot_command.vy, robot_command.w);
}

void Robot::chargeKicker() {
  UART_PRINTF("[Robot::chargeKicker]: Charging kicker...\r\n");
  kicker.Charge();
}

void Robot::stopChargeKicker() {
  UART_PRINTF("[Robot::stopChargeKicker]: Stopping kicker charge...\r\n");
  kicker.StopCharge();
}

bool Robot::UpdateKickerChargeTimer() { return kicker.IsChargeTimeElapsed(); }

bool Robot::IsKickerReady() {
  return kicker.IsCharged();
  UART_PRINTF("[Robot::IsKickerReady]: Kicker ready status: %d\r\n", kicker.IsCharged());
}

void Robot::TriggerKick(float power) {
  kicker.Kick(power);
  UART_PRINTF("[Robot::TriggerKick]: Triggering kick with power: %f\r\n", power);
}

void Robot::TriggerChip(float power) { kicker.Chip(power); }

float Robot::GetKickerVoltage() { return kicker.GetCapacitorVoltage(); }

float Robot::GetKickerTemperature() { return kicker.GetBoardTemperature(); }