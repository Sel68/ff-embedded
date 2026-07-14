#include "Robot.h"

void Robot::Init() {
  kicker.Init();
}

void Robot::ReceiveCommand(const RobotCommandMsg& cmd) {
  // store the received command
  robot_command = cmd;
  motor.SetBodyVelocity(cmd.vx, cmd.vy, cmd.w);
}

void Robot::chargeKicker() { 
  UART_PRINTF("[Robot::chargeKicker]: Charging kicker...\r\n");
  kicker.Charge(); }
bool Robot::IsKickerReady()  { return kicker.IsCharged(); }
void Robot::TriggerKick(float power) { kicker.Kick(power); }
void Robot::TriggerChip(float power) { kicker.Chip(power); }