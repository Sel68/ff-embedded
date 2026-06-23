#include "Robot.h"

void Robot::ReceiveCommand(const RobotCommandMsg& cmd) {
  // store the received command
  robot_command = cmd;

  motor.SetBodyVelocity(cmd.vx, cmd.vy, cmd.w);
}