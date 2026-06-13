#ifndef ROBOT_COMM_H
#define ROBOT_COMM_H

#include "NetworkConfig.h"

bool ReceiveBeacon(uint32_t timeout = NetworkTime::beacon_time);
bool AttemptRegistration();
void RunRobotScheduler();

#endif // ROBOT_COMM_H