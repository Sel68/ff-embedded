#include "RobotComm.h"

#include "EncodingDecoding.h"
#include "NetworkConfig.h"
#include "Sx1280.h"
#include "TaskManager.h"
#include "Timer.h"
#include "Uart.h"

extern uint8_t device_id;

bool robot_time_synchronized = false;
uint32_t robot_next_cycle_time = 0;
uint32_t robot_current_cycle_time = 0;
int32_t delta_t = 0;
int32_t offset = 0;
int received = 0;

void RunRobotScheduler() {
  if (!robot_time_synchronized) {
    UART_PRINTF(
        "\r\n\r\n\r\n################## REGISTRATION START "
        "###################\r\n");
    bool robot_registered = AttemptRegistration();

    if (robot_registered) {
      UART_PRINTF(COLOR_GREEN "[RunRobotScheduler]: Robot %d registered! (%d)\r\n", device_id,
                  DEVICE_ID);
      robot_current_cycle_time = robot_next_cycle_time;
      robot_next_cycle_time += NetworkTime::network_cycle_time;
    } else
      UART_PRINTF(COLOR_RED "[RunRobotScheduler]: Failed to register the robot" COLOR_RESET
                            "\r\n");

    UART_PRINTF(
        "############################# REGISTRATION FINISH ###########################\r\n");

    return;
  }

  {
    // Now sync the time
    // int t = GetCurrentCalibratedTimeUs();
    // robot_current_cycle_time =
    // t - (t % NetworkTime::network_cycle_time) + NetworkTime::network_cycle_time;
    // t = robot_current_cycle_time;
    // robot_current_cycle_time = ToDeviceTime(robot_current_cycle_time, offset);
    // UART_PRINTF("new cycle time is : %d. host: %d\r\n", robot_current_cycle_time, t);
    // osDelayUntil(pdMS_TO_TICKS(robot_current_cycle_time - NetworkTime::receive_offset));
    uint32_t t_start = robot_current_cycle_time - NetworkTime::receive_offset;
    WaitUntilUs(t_start);

    UART_PRINTF(COLOR_BLUE
                "\r\n\r\n\r\n\r\n######### [RunRobotScheduler]: [t: %d, "
                "t_host: %d, t_curr: %d] #########\r\n",
                t_start, ToHostTime(t_start, offset), GetCurrentTimeUs());
  }

  // 1. Receive beacon
  ReceiveBeacon(NetworkTime::beacon_time + NetworkTime::receive_offset);

  // 2. Wait until the next step
  uint32_t t = NetworkTime::GetRobotCommandStartTime(robot_current_cycle_time, device_id) -
               NetworkTime::receive_offset;
  // osDelayUntil(pdMS_TO_TICKS(t));
  WaitUntilUs(t);

  {
    UART_PRINTF(COLOR_BLUE
                "[RunRobotScheduler]: ROBOT COMMANDS [t: %d, t_host: %d, t_curr: %d]" COLOR_RESET
                "\r\n",
                t, ToHostTime(t, offset), GetCurrentTimeUs());
  }

  // 3. Robot commands
  ReceiveRobotCommand();

  // 4. Wait until the next step
  t = NetworkTime::GetRobotResponseStartTime(robot_current_cycle_time, device_id);
  // osDelayUntil(pdMS_TO_TICKS(t));
  WaitUntilUs(t);

  {
    UART_PRINTF(COLOR_BLUE
                "[RunRobotScheduler]: ROBOT RESPONSES [t: %d, t_host: %d, t_curr: %d]" COLOR_RESET
                "\r\n",
                t, ToHostTime(t, offset), GetCurrentTimeUs());
  }

  // 5. Robot response
  SendRobotResponse();

  // 6. Next cycle
  t = GetCurrentCalibratedTimeUs();
  robot_next_cycle_time =
      t - (t % NetworkTime::network_cycle_time) + NetworkTime::network_cycle_time;
  t = robot_next_cycle_time;
  robot_next_cycle_time = ToDeviceTime(robot_next_cycle_time, offset);
  robot_current_cycle_time = robot_next_cycle_time;
  UART_PRINTF("for next cycle. t_host now is %d. my cycle will be %d\r\n", t,
              robot_next_cycle_time);
}

uint8_t cmd_msg[NetworkConfig::radio_msg_payload_size + 1];

bool ReceiveRobotCommand(uint32_t timeout) {
  uint32_t t_now = GetCurrentTimeUs();
  uint32_t end_time = t_now + timeout + NetworkTime::receive_offset;
  while (t_now < end_time) {
    t_now = GetCurrentTimeUs();
    uint32_t t_should = NetworkTime::GetRobotCommandStartTime(robot_current_cycle_time, device_id);
    UART_PRINTF("[ReceiveRobotCommand]: t = %d (should be t = %d). gap t = %d\r\n", t_now,
                t_should, t_now - t_should);

    if (ReceiveRadioMsg(cmd_msg, end_time)) {
      if (cmd_msg[8] != (uint8_t)RadioMsgType::COMMAND) {
        UART_PRINTF("other msg. type: %d, dest: %d. ignore\r\n", cmd_msg[8], cmd_msg[9]);
        continue;
      }

      if (cmd_msg[9] != device_id) {
        UART_PRINTF(COLOR_RED "Received robot %d's command. Ignore" COLOR_RESET "\r\n",
                    cmd_msg[9]);
        continue;
      }

      uint32_t t1 = ((uint32_t)cmd_msg[0] << 24) | ((uint32_t)cmd_msg[1] << 16) |
                    ((uint32_t)cmd_msg[2] << 8) | ((uint32_t)cmd_msg[3]);
      offset = (static_cast<int32_t>(cmd_msg[4]) << 24) |
               (static_cast<int32_t>(cmd_msg[5]) << 16) | (static_cast<int32_t>(cmd_msg[6]) << 8) |
               (static_cast<int32_t>(cmd_msg[7]));

      uint16_t payload_len =
          (static_cast<uint16_t>(cmd_msg[10]) << 8) | static_cast<uint16_t>(cmd_msg[11]);

      std::string_view rob_i(reinterpret_cast<const char*>(&cmd_msg[13]), payload_len);

      RobotCommandMsg rob_cmd;
      if (!DeserializeRobotCommandMsg(rob_i, rob_cmd)) {
        UART_PRINTF("[RobotComm:UdpComm]: Failed to deserialize robot command message\r\n");
      }
      UART_PRINTF(
          "[RobotComm:UdpComm]: Deserialized. Robot %d: vx=%0.3f, "
          "vy=%0.3f, omega=%0.3f\r\n",
          rob_cmd.id, rob_cmd.vx, rob_cmd.vy, rob_cmd.w);

      // offset *= -1;
      // SetTimeOffset(offset);
      // TODO: see the payload...
      if (robot_time_synchronized &&
          std::abs(offset - GetTimeOffset()) > NetworkTime::time_offset_diff_thresh) {
        UART_PRINTF(COLOR_RED "[ReceiveRobotCommand]: TIME OFFSET DIFFERENCE" COLOR_RESET "\r\n");
        robot_time_synchronized = false;
        return false;
      }

      UART_PRINTF("change in offset: %d\r\n", (offset - GetTimeOffset()));
      UpdateTimeOffset(offset, !robot_time_synchronized);

      UART_PRINTF(COLOR_GREEN "[ReceiveRobotCommand]: T1 = %d. Offset: %d. offset: %d" COLOR_RESET
                              "\r\n",
                  t1, offset, GetTimeOffset());
      // Now sync the time
      if (!robot_time_synchronized) {
        int t = GetCurrentCalibratedTimeUs();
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
              GetCurrentTimeUs());
  sx1280_get_status();
  robot_time_synchronized = false;
  return false;
}

bool SendRobotResponse() {
  uint8_t msg[NetworkConfig::radio_msg_payload_size];
  PrepareRobotRadioMsg(msg, (uint8_t)RadioMsgType::RESPONSE);
  if (SendRadioMsg(msg)) {
    UART_PRINTF(COLOR_GREEN "[SendRobotResponse]: Sent robot response at t %d" COLOR_RESET "\r\n",
                GetCurrentTimeUs());
    return true;
  }

  UART_PRINTF(COLOR_RED "[SendRobotResponse]: FAILED TRANSMISSION TO BASE STATION" COLOR_RESET
                        "\r\n");
  sx1280_get_status();

  return false;
}

int num_beacons_received = 0;
int num_beacons = 1;

bool ReceiveBeacon(uint32_t timeout) {
  uint8_t msg[NetworkConfig::radio_msg_payload_size + 1];
  int current_time = GetCurrentTimeUs();
  uint32_t end_time = current_time + timeout;

  while (GetCurrentTimeUs() < end_time) {
    uint32_t t_should = NetworkTime::GetBeaconStartTime(robot_current_cycle_time);
    uint32_t t = GetCurrentTimeUs();
    UART_PRINTF("[ReceiveBeacon]: t = %d (should be t = %d). gap t = %d\r\n", t, t_should,
                t - t_should);
    if (ReceiveRadioMsg(msg, end_time)) {
      if (msg[8] != 0) {
        UART_PRINTF("[ReceiveBeacon]: Other msg. Ignore\r\n");
        continue;
      }

      uint32_t t1 = ((uint32_t)msg[0] << 24) | ((uint32_t)msg[1] << 16) | ((uint32_t)msg[2] << 8) |
                    ((uint32_t)msg[3]);
      uint32_t t2 = GetCurrentTimeUs();
      delta_t = t2 - t1;
      UART_PRINTF(COLOR_GREEN
                  "[ReceiveBeacon]: Beacon received! (T1 = %d, T2 = %d) Time taken: %d" COLOR_RESET
                  "\r\n",
                  t1, t2, t2 - robot_current_cycle_time);
      num_beacons_received++;
      num_beacons++;
      UART_PRINTF("Beacon recieve rate %0.2f\r\n", (float)num_beacons_received / num_beacons);
      return true;
    }
  }
  num_beacons++;
  UART_PRINTF(COLOR_RED "[ReceivedBeacon]: FAILED" COLOR_RESET "\r\n");
  sx1280_get_status();
  return false;
}

bool AttemptRegistration() {
  // ASSUMPTION
  robot_current_cycle_time = GetCurrentTimeUs();

  uint32_t t = robot_current_cycle_time;

  // 1. Wait until the current cycle time
  // osDelayUntil(pdMS_TO_TICKS(t));
  WaitUntilUs(t);

  {
    UART_PRINTF(COLOR_YELLOW
                "[AttemptRegistration]: NEW CYCLE. BEACON [t: %d, t_host: TODO]" COLOR_RESET
                "\r\n",
                t);
  }

  // 2. Receive Beacon
  if (!ReceiveBeacon(NetworkTime::network_cycle_time * 2)) return false;
  UART_PRINTF("time now is %d. device: %d\r\n", GetCurrentTimeUs(), device_id);

  // 2. Wait until this robot responds (After receiving beacon, you wait beac+udp+cmd+resp)
  // When we receive the beacon, the cycle time is probably BEACON_TIME before the current time
  // TODO: Predict this properly!!!!!!!!!
  robot_current_cycle_time = GetCurrentTimeUs() - 1215;  // - 10; // TODO: -5 works fine!
  UART_PRINTF("predicted new cycle time start: %d\r\n", robot_current_cycle_time);
  t = NetworkTime::GetRobotResponseStartTime(robot_current_cycle_time, device_id);
  // osDelayUntil(pdMS_TO_TICKS(t));
  UART_PRINTF("wait till %d\r\n", t);
  WaitUntilUs(t);

  {
    UART_PRINTF(COLOR_BLUE
                "[AttemptRegistration]: Send robot response [t: %d, t_host: ]" COLOR_RESET "\r\n",
                t);
  }

  // 3. Beacon is received. Send response
  UART_PRINTF("[sending robot response] time now is %d\r\n", GetCurrentTimeUs());
  if (!SendRobotResponse()) return false;

  // 4. Wait until base station sends command to this robot. IN THE NEXT CYCLE, NOT THE CURRENT ONE
  // t = robot_current_cycle_time + NetworkTime::network_cycle_time;
  // t = NetworkTime::GetRobotCommandStartTime(t, device_id);
  // UART_PRINTF("current time is %d. will wait till %d\r\n", GetCurrentTimeUs(), t);
  // osDelayUntil(pdMS_TO_TICKS(t));

  // {
  //   UART_PRINTF(COLOR_BLUE
  //               "[AttemptRegistration]: Receive robot command [t: %d, t_host: ]" COLOR_RESET
  //               "\r\n",
  //               t);
  // }

  if (!ReceiveRobotCommand(NetworkTime::network_cycle_time * 2)) return false;

  return true;
}
