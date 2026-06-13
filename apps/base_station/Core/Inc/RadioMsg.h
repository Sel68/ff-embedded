#ifndef RADIO_MSG_H
#define RADIO_MSG_H

#include "TaskManager.h"

enum class RadioMsgType { BEACON, COMMAND, RESPONSE };

void PrepareRadioMsg(uint8_t* msg, uint8_t, const std::string& payload = "");
bool SendRadioMsg(uint8_t* msg);
bool ReceiveRadioMsg(uint8_t* msg, uint32_t timeout);

#endif  // RADIO_MSG_H