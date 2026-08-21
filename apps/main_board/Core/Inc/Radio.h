#ifndef ROBOT_RADIO_H
#define ROBOT_RADIO_H

#include <string>

#include "FreeRTOS.h"
#include "NetworkConfig.h"
#include "semphr.h"

enum class RadioMsgType { BEACON, COMMAND, RESPONSE };

class Radio {
 public:
  Radio() {};
  void Init();
  void InitGPIO();
  void RunRobotScheduler();

  void PrepareRobotRadioMsg(uint8_t* msg, uint8_t msg_type, const std::string& payload = "");
  bool ProcessRobotCommand(uint8_t* command_msg);

  // Used in IRQ
  SemaphoreHandle_t chip_busy_sem;

 private:
  bool ReceiveBeacon(bool use_cycle_start_time = false,
                     uint32_t timeout = NetworkTime::beacon_time);
  bool AttemptRegistration();
  bool SendRobotResponse();
  bool SetupNewOffset(uint8_t* command_msg);
  bool ReceiveRobotCommand(uint32_t timeout = NetworkTime::robot_command_time);

  bool SendRadioMsg(uint8_t* msg);
  bool ReceiveRadioMsg(uint8_t* msg, uint32_t timeout);

  bool robot_time_synchronized = false;
  uint32_t robot_next_cycle_time = 0;
  uint32_t robot_current_cycle_time = 0;
  int32_t delta_t = 0;
  int32_t offset = 0;
  uint8_t radio_msg_seq_id = 0;
  int missed_sync_cycles = 0;
  int missed_sync_cycles_limit = 4;

  // The actual chip
  // TODO: Sx1280 class

  // Rx when polling from sx1280
  uint8_t rx[NetworkConfig::radio_msg_size];

  // Reused in radio functions
  uint8_t command_msg[NetworkConfig::radio_msg_payload_size + 1];
};

#endif  // ROBOT_RADIO_H
