#include "BaseStationComm.h"

#include <string>

#include "Sx1280.h"
#include "TaskManager.h"
#include "Uart.h"

uint32_t current_cycle_time = 0;
int32_t device_offset[SystemConstants::num_robots + 1] = {0};
int receive_offset = 10;

void RunBaseStationScheduler() {
  device_offset[0] = 0;
  uint32_t t = current_cycle_time;

  // 1. Wait until the current cycle time
  osDelayUntil(t);

  {
    UART_PRINTF(
        COLOR_BLUE
        "\r\n\r\n[RunBaseStationScheduler]: NEW CYCLE. BEACON [t: %d, t_host: TODO]" COLOR_RESET
        "\r\n",
        t);
  }

  // 2. Send beacon
  SendBeacon();

  // 3. Wait until the next step
  t = NetworkTime::GetUdpStartTime(current_cycle_time);
  osDelayUntil(t);

  {
    UART_PRINTF(
        COLOR_BLUE "[RunBaseStationScheduler]: UDP [t: %d, t_host: TODO]" COLOR_RESET "\r\n", t);
  }

  // 4.
  UdpComm();

  // 5. Wait until the next step
  t = NetworkTime::GetRobotCommandStartTime(current_cycle_time);
  osDelayUntil(t);

  {
    UART_PRINTF(COLOR_BLUE
                "[RunBaseStationScheduler]: ROBOT COMMANDS [t: %d, t_host: TODO]" COLOR_RESET
                "\r\n",
                t);
  }

  // 6.
  SendRobotCommands();

  // 5. Wait until the next step
  t = NetworkTime::GetRobotResponseStartTime(current_cycle_time - receive_offset);
  osDelayUntil(t);

  {
    UART_PRINTF(COLOR_BLUE
                "[RunBaseStationScheduler]: ROBOT RESPONSES [t: %d, t_host: TODO]" COLOR_RESET
                "\r\n",
                t);
  }

  // 7.
  GetRobotResponses();

  // 8. Next cycle
  uint32_t next_cycle_time = current_cycle_time + NetworkTime::network_cycle_time;
  current_cycle_time = next_cycle_time;
}

void UdpComm() {}

void SendBeacon() {
  uint8_t msg[NetworkConfig::radio_msg_payload_size];
  PrepareBaseStationRadioMsg(msg, (uint8_t)RadioMsgType::BEACON);
  if (SendRadioMsg(msg)) {
    UART_PRINTF(COLOR_GREEN "[SendBeacon]: Sent beacon at t %d" COLOR_RESET "\r\n",
                GetCurrentCalibratedTimeSTM());
  } else {
    UART_PRINTF(COLOR_RED "[SendBeacon]: FAILED BEACON TRANSMISSION" COLOR_RESET "\r\n");
  }
}

void ProcessRobotResponse(uint8_t* msg, uint8_t robot_id) {
  uint32_t t4 = GetCurrentCalibratedTimeSTM();

  uint32_t t3 = ((uint32_t)msg[0] << 24) | ((uint32_t)msg[1] << 16) | ((uint32_t)msg[2] << 8) |
                ((uint32_t)msg[3]);

  int32_t t2_t1 = (static_cast<int32_t>(msg[4]) << 24) | (static_cast<int32_t>(msg[5]) << 16) |
                  (static_cast<int32_t>(msg[6]) << 8) | (static_cast<int32_t>(msg[7]));
  int32_t t4_t3 = t4 - t3;

  int32_t offset = (t4_t3 - t2_t1) / 2;

  device_offset[robot_id] = offset;
}

void GetRobotResponses() {
  uint32_t timeout = NetworkTime::robot_response_time + receive_offset;

  // TODO: +1 not needed later when msg is not string but the encoded command
  uint8_t msg[NetworkConfig::radio_msg_payload_size + 1];

  for (int i = 1; i <= SystemConstants::num_robots; ++i) {
    // 1. Wait until this robot's command start time
    osDelayUntil(NetworkTime::GetRobotResponseStartTime(current_cycle_time, i) - receive_offset);
    UART_PRINTF("start receiving response at: %d\r\n", GetCurrentTimeSTM());

    // 2. Receive response from this robot
    if (ReceiveRadioMsg(msg, timeout)) {
      if (msg[8] != 2) {
        UART_PRINTF("not a response msg: type %d\r\n", msg[8]);
        --i;
        continue;
      }
      uint32_t t3 = ((uint32_t)msg[0] << 24) | ((uint32_t)msg[1] << 16) | ((uint32_t)msg[2] << 8) |
                    ((uint32_t)msg[3]);

      UART_PRINTF(COLOR_GREEN "[SendRobotCommands]: Response from robot %d. T3: %d" COLOR_RESET
                              "\r\n",
                  i, t3);
      ProcessRobotResponse(msg, i);
    } else {
      UART_PRINTF(COLOR_RED "[SendRobotCommands]: FAILED RESPONSE OF ROBOT %d. t = %d" COLOR_RESET
                            "\r\n",
                  i, GetCurrentTimeSTM());
      // device_offset[i] = 0;
    }

    timeout = NetworkTime::robot_response_time;
  }
}

void SendRobotCommands() {
  uint8_t msg[NetworkConfig::radio_msg_payload_size];
  for (int i = 1; i <= SystemConstants::num_robots; ++i) {
    // 1. Wait until this robot's command start time
    // UART_PRINTF("[SendRobotCommands]: time is %d \r\n", GetCurrentCalibratedTimeSTM());
    osDelayUntil(NetworkTime::GetRobotCommandStartTime(current_cycle_time, i));

    // 2. Send command to this robot
    std::string payload = "Message from robot " + std::to_string(i);
    // UART_PRINTF("[SendRobotCommands]: time is %d\r\n", GetCurrentCalibratedTimeSTM());
    PrepareBaseStationRadioMsg(msg, (uint8_t)RadioMsgType::COMMAND, i, payload);
    if (SendRadioMsg(msg)) {
      UART_PRINTF(COLOR_GREEN "[SendRobotCommands]: Sent to robot %d" COLOR_RESET "\r\n", i);
    } else {
      UART_PRINTF(
          COLOR_RED "[SendRobotCommands]: FAILED TRANSMISSION TO ROBOT %d" COLOR_RESET "\r\n", i);
    }
  }
}