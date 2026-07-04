#ifndef BASE_STATION_COMM_H
#define BASE_STATION_COMM_H

#include <cstdint>

void GetRobotResponses();
void SendBeacon();
void RunBaseStationScheduler();
void UdpComm();
void SendRobotCommands();

#endif  // BASE_STATION_COMM_H