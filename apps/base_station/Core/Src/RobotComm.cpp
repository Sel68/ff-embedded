#include "RobotComm.h"

#include "NetworkConfig.h"
#include "Sx1280.h"
#include "TaskManager.h"
#include "Uart.h"

extern uint8_t device_id;

bool robot_time_synchronized = false;
uint32_t robot_next_cycle_time = 0;
uint32_t robot_current_cycle_time = 0;
int32_t delta_t = 0;
int32_t offset = 0;

extern int receive_offset;

void RunRobotScheduler() {
  if (!robot_time_synchronized) {
    bool robot_registered = AttemptRegistration();

    if (robot_registered)
      UART_PRINTF(COLOR_GREEN "[RunRobotScheduler]: Robot %d registered! (%d)\r\n", device_id,
                  DEVICE_ID);

    else
      UART_PRINTF(COLOR_RED "[RunRobotScheduler]: Failed to register the robot" COLOR_RESET
                            "\r\n");

    return;
  }

  {
    robot_current_cycle_time = robot_next_cycle_time;
    robot_next_cycle_time += NetworkTime::network_cycle_time;

    // Now sync the time
    int t = GetCurrentCalibratedTimeSTM();
    // robot_current_cycle_time =
    // t - (t % NetworkTime::network_cycle_time) + NetworkTime::network_cycle_time;
    // t = robot_current_cycle_time;
    // robot_current_cycle_time = ToDeviceTime(robot_current_cycle_time, offset);
    // UART_PRINTF("new cycle time is : %d. host: %d\r\n", robot_current_cycle_time, t);
    osDelayUntil(robot_current_cycle_time - receive_offset);
    UART_PRINTF(COLOR_BLUE "\r\n[RunRobotScheduler]: [t: %d, t_host: %d]\r\n",
                robot_current_cycle_time - receive_offset,
                ToHostTime(robot_current_cycle_time - receive_offset, offset));
  }

  // 1. Receive beacon
  ReceiveBeacon(NetworkTime::beacon_time + receive_offset);

  // 2. Wait until the next step
  uint32_t t =
      NetworkTime::GetRobotCommandStartTime(robot_current_cycle_time, device_id) - receive_offset;
  osDelayUntil(t);

  {
    UART_PRINTF(COLOR_BLUE "[RunRobotScheduler]: ROBOT COMMANDS [t: %d, t_host: %d]" COLOR_RESET
                           "\r\n",
                t, ToHostTime(t, offset));
  }

  // 3. Robot commands
  ReceiveRobotCommand();

  // 4. Wait until the next step
  t = NetworkTime::GetRobotResponseStartTime(robot_current_cycle_time, device_id);
  osDelayUntil(t);

  {
    UART_PRINTF(COLOR_BLUE "[RunRobotScheduler]: ROBOT RESPONSES [t: %d, t_host: %d]" COLOR_RESET
                           "\r\n",
                t, ToHostTime(t, offset));
  }

  // 5. Robot response
  SendRobotResponse();
}

bool ReceiveRobotCommand(uint32_t timeout) {
  uint8_t msg[NetworkConfig::radio_msg_payload_size + 1];
  uint32_t end_time = GetCurrentTimeSTM() + timeout;
  while (GetCurrentTimeSTM() < end_time) {
    if (ReceiveRadioMsg(msg, end_time - GetCurrentTimeSTM())) {
      if (msg[8] != (uint8_t)RadioMsgType::COMMAND) {
        UART_PRINTF("other msg. type: %d, dest: %d. ignore\r\n", msg[8], msg[9]);
        continue;
      }

      if (msg[9] != device_id) {
        UART_PRINTF(COLOR_RED "Received robot %d's command. Ignore" COLOR_RESET "\r\n");
        continue;
      }

      uint32_t t1 = ((uint32_t)msg[0] << 24) | ((uint32_t)msg[1] << 16) | ((uint32_t)msg[2] << 8) |
                    ((uint32_t)msg[3]);
      offset = (static_cast<int32_t>(msg[4]) << 24) | (static_cast<int32_t>(msg[5]) << 16) |
               (static_cast<int32_t>(msg[6]) << 8) | (static_cast<int32_t>(msg[7]));
      // offset *= -1;
      // SetTimeOffset(offset);

      if (robot_time_synchronized && std::abs(offset - GetTimeOffset()) > 4) {
        UART_PRINTF(COLOR_RED "[ReceiveRobotCommand]: TIME OFFSET DIFFERENCE" COLOR_RESET "\r\n");
        robot_time_synchronized = false;
        return false;
      }

      UpdateTimeOffset(offset, !robot_time_synchronized);

      UART_PRINTF(COLOR_GREEN "[ReceiveRobotCommand]: T1 = %d. Offset: %d. offset: %d" COLOR_RESET
                              "\r\n",
                  t1, offset, GetTimeOffset());

      // Now sync the time
      if (!robot_time_synchronized) {
        int t = GetCurrentCalibratedTimeSTM();
        robot_next_cycle_time =
            t - (t % NetworkTime::network_cycle_time) + NetworkTime::network_cycle_time;
        t = robot_next_cycle_time;
        robot_next_cycle_time = ToDeviceTime(robot_next_cycle_time, offset);
        UART_PRINTF("new cycle time is : %d. host: %d\r\n", robot_next_cycle_time, t);

        robot_time_synchronized = true;
      }
      return true;
    }
  }
  UART_PRINTF(COLOR_RED "[ReceiveRobotCommand]: FAILED. t: %d" COLOR_RESET "\r\n",
              GetCurrentTimeSTM());
  robot_time_synchronized = false;
  return false;
}

bool SendRobotResponse() {
  uint8_t msg[NetworkConfig::radio_msg_payload_size];
  PrepareRobotRadioMsg(msg, (uint8_t)RadioMsgType::RESPONSE);
  if (SendRadioMsg(msg)) {
    UART_PRINTF(COLOR_GREEN "[SendRobotResponse]: Sent robot response at t %d" COLOR_RESET "\r\n",
                GetCurrentTimeSTM());
    return true;
  }

  UART_PRINTF(COLOR_RED "[SendRobotResponse]: FAILED TRANSMISSION TO BASE STATION" COLOR_RESET
                        "\r\n");

  return false;
}

bool ReceiveBeacon(uint32_t timeout) {
  uint8_t msg[NetworkConfig::radio_msg_payload_size + 1];
  int current_time = GetCurrentTimeSTM();
  uint32_t end_time = current_time + timeout;

  while (GetCurrentTimeSTM() < end_time) {
    int time_remaining = end_time - GetCurrentTimeSTM();
    // UART_PRINTF("[ReceiveBeacon]: Time remaining is: %d\r\n", time_remaining);
    if (ReceiveRadioMsg(msg, time_remaining)) {
      if (msg[8] != 0) {
        UART_PRINTF("[ReceiveBeacon]: Other msg. Ignore\r\n");
        continue;
      }

      uint32_t t1 = ((uint32_t)msg[0] << 24) | ((uint32_t)msg[1] << 16) | ((uint32_t)msg[2] << 8) |
                    ((uint32_t)msg[3]);
      uint32_t t2 = GetCurrentTimeSTM();
      delta_t = t2 - t1;
      UART_PRINTF(COLOR_GREEN "[ReceiveBeacon]: Beacon received! (T1 = %d, T2 = %d)" COLOR_RESET
                              "\r\n",
                  t1, t2);
      return true;
    }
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
        COLOR_YELLOW
        "\r\n\r\n[AttemptRegistration]: NEW CYCLE. BEACON [t: %d, t_host: TODO]" COLOR_RESET
        "\r\n",
        t);
  }

  // 2. Receive Beacon
  if (!ReceiveBeacon(NetworkTime::network_cycle_time * 2)) return false;
  UART_PRINTF("time now is %d. device: %d\r\n", GetCurrentTimeSTM(), device_id);

  // 2. Wait until this robot responds (After receiving beacon, you wait beac+udp+cmd+resp)
  // When we receive the beacon, the cycle time is probably BEACON_TIME before the current time
  robot_current_cycle_time = GetCurrentTimeSTM() + 10; // - 10; // TODO: -5 works fine!
  // UART_PRINTF("predicted new cycle time start: %d\r\n", robot_current_cycle_time);
  t = NetworkTime::GetRobotResponseStartTime(robot_current_cycle_time, device_id);
  osDelayUntil(t);

  {
    UART_PRINTF(COLOR_BLUE
                "[AttemptRegistration]: Send robot response [t: %d, t_host: ]" COLOR_RESET "\r\n",
                t);
  }

  // 3. Beacon is received. Send response
  UART_PRINTF("[sending robot response] time now is %d\r\n", GetCurrentTimeSTM());
  if (!SendRobotResponse()) return false;

  // 4. Wait until base station sends command to this robot. IN THE NEXT CYCLE, NOT THE CURRENT ONE
  // t = robot_current_cycle_time + NetworkTime::network_cycle_time;
  // t = NetworkTime::GetRobotCommandStartTime(t, device_id);
  // UART_PRINTF("current time is %d. will wait till %d\r\n", GetCurrentTimeSTM(), t);
  // osDelayUntil(t);

  // {
  //   UART_PRINTF(COLOR_BLUE
  //               "[AttemptRegistration]: Receive robot command [t: %d, t_host: ]" COLOR_RESET
  //               "\r\n",
  //               t);
  // }

  if (!ReceiveRobotCommand(NetworkTime::network_cycle_time * 2)) return false;

  return true;
}
