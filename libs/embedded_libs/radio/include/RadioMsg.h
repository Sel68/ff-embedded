#ifndef RADIO_MSG_H
#define RADIO_MSG_H

#include <cstring>
#include <string>
#include "NetworkConfig.h"
#include "Uart.h"
#include "semphr.h"
#include "Sx1280Port.h"

enum class RadioMsgType { BEACON, COMMAND, RESPONSE };

void PrepareRobotRadioMsg(uint8_t* msg, uint8_t msg_type, const std::string& payload = "");
void PrepareBaseStationRadioMsg(uint8_t* msg, uint8_t msg_type, uint8_t destination_id = 0, const std::string_view& payload = "");
bool SendRadioMsg(uint8_t* msg);
bool ReceiveRadioMsg(uint8_t* msg, uint32_t timeout);

#endif  // RADIO_MSG_H