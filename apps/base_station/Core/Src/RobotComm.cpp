#include "RobotComm.h"

#include "NetworkConfig.h"
#include "Sx1280.h"
#include "TaskManager.h"
#include "Uart.h"

extern uint8_t device_id;

uint32_t robot_current_cycle_time = 0;

void RunRobotScheduler() {
  if (!AttemptRegistration()) {
    UART_PRINTF(COLOR_RED "[RunRobotScheduler]: Failed to register the robot" COLOR_RESET "\r\n");
    return;
  }

  UART_PRINTF(COLOR_GREEN "[RunRobotScheduler]: Robot %d registered!\r\n", device_id);
}

bool ReceiveRobotCommand(uint32_t timeout) {
  uint8_t msg[NetworkConfig::radio_msg_payload_size + 1];

  if (ReceiveRadioMsg(msg, timeout)) {
    if (msg[8] != (uint8_t)RadioMsgType::COMMAND)

    uint32_t t1 = ((uint32_t)msg[0] << 24) | ((uint32_t)msg[1] << 16) | ((uint32_t)msg[2] << 8) |
                  ((uint32_t)msg[3]);
    UART_PRINTF(COLOR_GREEN "[ReceiveBeacon]: T1 = %d" COLOR_RESET "\r\n", t1);
    return true;
  }

  UART_PRINTF(COLOR_RED "[ReceivedBeacon]: FAILED" COLOR_RESET "\r\n");
  return false;
}

bool SendRobotResponse() {
  uint8_t msg[NetworkConfig::radio_msg_payload_size];
  PrepareRadioMsg(msg, (uint8_t)RadioMsgType::RESPONSE);
  if (SendRadioMsg(msg)) {
    UART_PRINTF(COLOR_GREEN "[SendBeacon]: Sent robot response at t %d" COLOR_RESET "\r\n",
                GetCurrentTimeSTM());
    return true;
  }

  UART_PRINTF(COLOR_RED "[SendRobotCommands]: FAILED TRANSMISSION TO BASE STATION" COLOR_RESET
                        "\r\n");

  return false;
}

bool ReceiveBeacon(uint32_t timeout) {
  uint8_t msg[NetworkConfig::radio_msg_payload_size + 1];
  int current_time = GetCurrentTimeSTM();
  int end_time = current_time + timeout;

  while (current_time < end_time) {
    if (ReceiveRadioMsg(msg, end_time - current_time)) {
      if (msg[8] != 0) {
        UART_PRINTF("[ReceiveBeacon]: Other msg. Ignore\r\n");
        continue;
      }

      uint32_t t1 = ((uint32_t)msg[0] << 24) | ((uint32_t)msg[1] << 16) | ((uint32_t)msg[2] << 8) |
                    ((uint32_t)msg[3]);
      uint32_t t2 = GetCurrentTimeSTM();
      UART_PRINTF(COLOR_GREEN "[ReceiveBeacon]: T1 = %d, T2 = %d" COLOR_RESET "\r\n", t1, t2);
      return true;
    }
    current_time = GetCurrentTimeSTM();
  }

  UART_PRINTF(COLOR_RED "[ReceivedBeacon]: FAILED" COLOR_RESET "\r\n");
  return false;
}

bool AttemptRegistration() {
  // ASSUMPTION
  robot_current_cycle_time = GetCurrentTimeSTM();

  uint32_t t = robot_current_cycle_time;

  // 1. Wait until the current cycle time
  osDelayUntil(t);

  {
    UART_PRINTF(
        COLOR_BLUE
        "\r\n\r\n[AttemptRegistration]: NEW CYCLE. BEACON [t: %d, t_host: TODO]" COLOR_RESET
        "\r\n",
        t);
  }

  // 2. Receive Beacon
  if (!ReceiveBeacon(NetworkTime::network_cycle_time)) return false;

  // 2. Wait until this robot responds (After receiving beacon, you wait beac+udp+cmd+resp)
  // When we receive the beacon, the cycle time is probably BEACON_TIME before the current time
  robot_current_cycle_time = GetCurrentTimeSTM() - 5;
  UART_PRINTF("predicted new cycle time start: %d\r\n", robot_current_cycle_time);
  t = NetworkTime::GetRobotResponseStartTime(robot_current_cycle_time, device_id);
  osDelayUntil(t);

  {
    UART_PRINTF(COLOR_BLUE
                "[AttemptRegistration]: Send robot response [t: %d, t_host: ]" COLOR_RESET "\r\n",
                t);
  }

  // 3. Beacon is received. Send response
  if (!SendRobotResponse()) return false;

  // 4. Wait until base station sends command to this robot. IN THE NEXT CYCLE, NOT THE CURRENT ONE
  t = robot_current_cycle_time + NetworkTime::network_cycle_time;
  t = NetworkTime::GetRobotCommandStartTime(t, device_id);
  osDelayUntil(t);

  {
    UART_PRINTF(COLOR_BLUE
                "[AttemptRegistration]: Receive robot command [t: %d, t_host: ]" COLOR_RESET
                "\r\n",
                t);
  }

  if (!ReceiveRobotCommand()) return false;

  static int counter = 0;
  UART_PRINTF("atttemp reg %d\r\n", ++counter);

  return true;
}
