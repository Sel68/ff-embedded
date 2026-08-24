#include "Robot.h"

void Robot::Init() { kicker.Init(); }

void Robot::ReceiveCommand(const RobotCommandMsg& cmd) {
  // store the received command
  robot_command = cmd;
  this->drib = robot_command.dribblerVal;
  motor.SetBodyVelocity(robot_command.vx, robot_command.vy, robot_command.w);
}

bool Robot::chargeKicker() {
  UART_PRINTF("[Robot::chargeKicker]: Charging kicker...\r\n");
  return kicker.Charge();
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

void Robot::TriggerKick(float target_velocity) {
  kicker.Kick(target_velocity);
  UART_PRINTF(
      "[Robot::TriggerKick]: Triggering kick with target velocity: %0.2f "
      "m/s\r\n",
      target_velocity);
}

void Robot::TriggerChip(float power) { kicker.Chip(power); }

float Robot::GetKickerVoltage() { return kicker.GetCapacitorVoltage(); }

float Robot::GetKickerTemperature() { return kicker.GetBoardTemperature(); }