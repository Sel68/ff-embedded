#ifndef ROBOT_COMM_H
#define ROBOT_COMM_H

#include "NetworkConfig.h"
#include "RadioMsg.h"

bool ReceiveBeacon(uint32_t timeout = NetworkTime::beacon_time);
bool AttemptRegistration();
bool SendRobotResponse();
void RunRobotScheduler();
bool ReceiveRobotCommand(uint32_t timeout = NetworkTime::robot_command_time);

#endif // ROBOT_COMM_H