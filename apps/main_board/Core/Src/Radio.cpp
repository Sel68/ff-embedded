#include <cstdlib>

#include "Radio.h"

#include "RadioMsg.h"
#include "Sx1280.h"
#include "Sx1280Port.h"
#include "TaskManager.h"
#include "Timer.h"
#include "Timing.h"
#include "Uart.h"
#include "main.h"
#include "RobotMotors.h"

void Radio::Init() {
  chip_busy_sem = xSemaphoreCreateBinary();

  WaitMs(5);
  sx1280_first_contact();
  if (sx1280_config_gfsk() != 0) {
    UART_PRINTF(COLOR_RED "[TaskManager::CommTask]: Failed GFSK config" COLOR_RESET "\r\n");
  }
  WaitMs(5);
}

void Radio::RunRobotScheduler() {
  if (!robot_time_synchronized) {
    for (uint8_t i = 0; i < SystemConstants::num_motors; ++i) {
      Motors::current_speed[i] = 0;
    }

    UART_PRINTF("\r\n\r\n##### REGISTRATION START ######\r\n");
    bool robot_registered = AttemptRegistration();

    if (robot_registered) {
      UART_PRINTF(COLOR_GREEN "[RunRobotScheduler]: Robot %d registered! (%d)" COLOR_RESET "\r\n",
                  device_id, DEVICE_ID);
      robot_current_cycle_time = robot_next_cycle_time;
      robot_next_cycle_time += NetworkTime::network_cycle_time;
    } else
      UART_PRINTF(COLOR_RED "[RunRobotScheduler]: Failed to register the robot" COLOR_RESET
                            "\r\n");

    UART_PRINTF(
        "############################# REGISTRATION FINISH ###########################\r\n");
    UART_PRINT("\r\n\r\n");

    return;
  }

  {
    uint32_t t_start = robot_current_cycle_time - NetworkTime::receive_offset;
    WaitUntilUs(t_start);
    uint32_t t_curr = GetCurrentTimeUs();
    // UART_PRINTF(COLOR_BLUE
    //             "\r\n\r\n\r\n\r\n[RunRobotScheduler]: [t_cyc: %u, "
    //             "t_host: %u, t_curr: %u] #########\r\n",
    //             t_start, ToHostTime(t_start, offset), t_curr);

    int32_t t_diff = t_curr - t_start;
    if (t_diff > 50 || t_diff < 0) {
      UART_PRINTF(COLOR_RED "[Radio::RunRobotScheduler]: HUGE TIME DIFFERENCE" COLOR_RESET "\r\n");
      while (1) {
      }
    }
  }
  // 1. Receive beacon
  ReceiveBeacon(true, NetworkTime::beacon_time + NetworkTime::receive_offset);

  // 2. Wait until the next step
  uint32_t t = NetworkTime::GetRobotCommandStartTime(robot_current_cycle_time, device_id) -
               NetworkTime::receive_offset;
  // osDelayUntil(pdMS_TO_TICKS(t));
  WaitUntilUs(t);

  // {
  //   UART_PRINTF(
  //       COLOR_BLUE
  //       "[RunRobotScheduler]: ROBOT COMMANDS [t_cyc: %u, t_host: %u, t_curr: %u]" COLOR_RESET
  //       "\r\n",
  //       t, ToHostTime(t, offset), GetCurrentTimeUs());
  // }

  // 3. Robot commands
  if (ReceiveRobotCommand()) {
    missed_sync_cycles = 0;
  } else {
    UART_PRINTF(COLOR_RED "[RunRobotScheduler]: Missed cmd" COLOR_RESET "\r\n");
    missed_sync_cycles++;
    if (missed_sync_cycles >= missed_sync_cycles_limit) {
      UART_PRINTF(COLOR_RED "[RunRobotScheduler]: Lost sync after %d missed cycles" COLOR_RESET
                            "\r\n",
                  missed_sync_cycles);
      robot_time_synchronized = false;
      missed_sync_cycles = 0;
      return;
    }
  }

  // 4. Wait until the next step
  t = NetworkTime::GetRobotResponseStartTime(robot_current_cycle_time, device_id);
  // osDelayUntil(pdMS_TO_TICKS(t));
  WaitUntilUs(t);

  // {
  //   UART_PRINTF(COLOR_BLUE
  //               "[RunRobotScheduler]: ROBOT RESPONSES [t: %u, t_host: %u, t_curr: %u]"
  //               COLOR_RESET
  //               "\r\n",
  //               t, ToHostTime(t, offset), GetCurrentTimeUs());
  // }

  // 5. Robot response
  SendRobotResponse();

  // 6. Next cycle
  t = GetCurrentCalibratedTimeUs();
  robot_next_cycle_time =
      t - (t % NetworkTime::network_cycle_time) + NetworkTime::network_cycle_time;
  t = robot_next_cycle_time;
  robot_next_cycle_time = ToDeviceTime(robot_next_cycle_time, offset);
  robot_current_cycle_time = robot_next_cycle_time;

  // 6.1 Overflow
  // 0, 1, 2, ........ 4b, 0, 1, 2, ....   40
  bool overflow_in_robot = robot_current_cycle_time + NetworkTime::network_cycle_time >= INT32_MAX;
  bool overflow_in_base_station =
      ToHostTime(robot_current_cycle_time, offset) + NetworkTime::network_cycle_time >= INT32_MAX;
  if (overflow_in_robot || overflow_in_base_station) {
    UART_PRINTF(COLOR_RED
                "[Radio::RunRobotScheduler]: Overflow in robot/base_station [%d, %d]" COLOR_RESET
                "\r\n",
                overflow_in_robot, overflow_in_base_station);
    TIM2->CNT = 0;
    robot_time_synchronized = false;
  }
}

bool Radio::ReceiveRobotCommand(uint32_t timeout) {
  uint32_t t_now = GetCurrentTimeUs();
  uint32_t end_time = t_now + timeout + NetworkTime::receive_offset;
  while (GetCurrentTimeUs() < end_time) {
    if (ReceiveRadioMsg(command_msg, end_time)) {
      if (command_msg[8] != (uint8_t)RadioMsgType::COMMAND) {
        UART_PRINTF("other msg. type: %d, dest: %d. ignore\r\n", command_msg[8], command_msg[9]);
        continue;
      }

      if (command_msg[9] != device_id) {
        UART_PRINTF(COLOR_RED "Received robot %d's command. Ignore" COLOR_RESET "\r\n",
                    command_msg[9]);
        continue;
      }

      // UART_PRINTF("received correct msg\r\n");
      return ProcessRobotCommand(command_msg);
    }
  }
  sx1280_get_status();
  return false;
}

bool Radio::SendRobotResponse() {
  uint8_t msg[NetworkConfig::radio_msg_payload_size];
  PrepareRobotRadioMsg(msg, (uint8_t)RadioMsgType::RESPONSE);
  if (SendRadioMsg(msg)) {
    // UART_PRINTF(COLOR_GREEN "[SendRobotResponse]: Sent robot response at t %d" COLOR_RESET
    // "\r\n",
    //             GetCurrentTimeUs());
    return true;
  }

  UART_PRINTF(COLOR_RED "[SendRobotResponse]: FAILED TRANSMISSION TO BASE STATION" COLOR_RESET
                        "\r\n");
  sx1280_get_status();

  return false;
}

int num_beacons_received = 0;
int num_beacons = 1;

bool Radio::ReceiveBeacon(bool use_cycle_start_time, uint32_t timeout) {
  uint8_t msg[NetworkConfig::radio_msg_payload_size + 1];
  uint32_t current_time = use_cycle_start_time ? robot_current_cycle_time : GetCurrentTimeUs();
  uint32_t end_time = current_time + timeout;

  while (GetCurrentTimeUs() < end_time) {
    // UART_PRINTF("[Radio::ReceiveBeacon]: t %u, end %u\r\n", GetCurrentTimeUs(), end_time);
    if (ReceiveRadioMsg(msg, end_time)) {
      if (msg[8] != 0) {
        UART_PRINTF("[ReceiveBeacon]: Other msg. Ignore\r\n");
        continue;
      }

      uint32_t t1 = ((uint32_t)msg[0] << 24) | ((uint32_t)msg[1] << 16) | ((uint32_t)msg[2] << 8) |
                    ((uint32_t)msg[3]);
      uint32_t t2 = GetCurrentTimeUs();
      delta_t = t2 - t1;
      // UART_PRINTF(COLOR_GREEN
      //             "[ReceiveBeacon]: Beacon received! (T1 = %u, T2 = %u) Time taken: %d"
      //             COLOR_RESET
      //             "\r\n",
      //             t1, t2, t2 - robot_current_cycle_time);
      return true;
    }
  }
  UART_PRINTF(COLOR_RED "[ReceivedBeacon]: FAILED" COLOR_RESET "\r\n");
  sx1280_get_status();
  return false;
}

bool Radio::AttemptRegistration() {
  // ASSUMPTION
  robot_current_cycle_time = GetCurrentTimeUs();

  uint32_t t = robot_current_cycle_time;

  // 1. Wait until the current cycle time
  // osDelayUntil(pdMS_TO_TICKS(t));
  WaitUntilUs(t);

  {
    UART_PRINTF(COLOR_YELLOW
                "[AttemptRegistration]: NEW CYCLE. BEACON [t: %u, t_host: TODO]" COLOR_RESET
                "\r\n",
                t);
  }

  // 2. Receive Beacon
  if (!ReceiveBeacon(false, NetworkTime::network_cycle_time * 2)) return false;
  UART_PRINTF("time now is %u. device: %d\r\n", GetCurrentTimeUs(), device_id);

  // 2. Wait until this robot responds (After receiving beacon, you wait beac+udp+cmd+resp)
  // When we receive the beacon, the cycle time is probably BEACON_TIME before the current time
  // TODO: Predict this properly!!!!!!!!!
  robot_current_cycle_time = GetCurrentTimeUs() - 1215;  // - 10; // TODO: -5 works fine!
  UART_PRINTF("predicted new cycle time start: %d\r\n", robot_current_cycle_time);
  t = NetworkTime::GetRobotResponseStartTime(robot_current_cycle_time, device_id);
  // osDelayUntil(pdMS_TO_TICKS(t));
  UART_PRINTF("wait till %u\r\n", t);
  WaitUntilUs(t);

  {
    UART_PRINTF(COLOR_BLUE
                "[AttemptRegistration]: Send robot response [t: %u, t_host: ]" COLOR_RESET "\r\n",
                t);
  }

  // 3. Beacon is received. Send response
  // UART_PRINTF("[sending robot response] time now is %u\r\n", GetCurrentTimeUs());
  if (!SendRobotResponse()) return false;

  // 4. Wait until base station sends command to this robot. IN THE NEXT CYCLE, NOT THE CURRENT
  // ONE t = robot_current_cycle_time + NetworkTime::network_cycle_time; t =
  // NetworkTime::GetRobotCommandStartTime(t, device_id); UART_PRINTF("current time is %d. will
  // wait till %d\r\n", GetCurrentTimeUs(), t); osDelayUntil(pdMS_TO_TICKS(t));

  {
    UART_PRINTF(COLOR_BLUE
                "[AttemptRegistration]: Receive robot command [t: %d, t_host: ]" COLOR_RESET
                "\r\n",
                t);
  }

  if (!ReceiveRobotCommand(NetworkTime::network_cycle_time * 2)) return false;

  return true;
}

bool Radio::SetupNewOffset(uint8_t* command_msg) {
  offset = (static_cast<int32_t>(command_msg[4]) << 24) |
           (static_cast<int32_t>(command_msg[5]) << 16) |
           (static_cast<int32_t>(command_msg[6]) << 8) | (static_cast<int32_t>(command_msg[7]));
  uint32_t offset_diff = std::abs(offset - GetTimeOffset());
  if (robot_time_synchronized && offset_diff > NetworkTime::time_offset_diff_thresh) {
    UART_PRINTF(COLOR_RED "[ReceiveRobotCommand]: TIME OFFSET DIFFERENCE" COLOR_RESET "\r\n");
    robot_time_synchronized = false;
    return false;
  }

  UpdateTimeOffset(offset);
  return true;
}

bool Radio::ProcessRobotCommand(uint8_t* command_msg) {
  if (!SetupNewOffset(command_msg)) return false;

  uint16_t payload_len =
      (static_cast<uint16_t>(command_msg[10]) << 8) | static_cast<uint16_t>(command_msg[11]);

  std::string_view rob_i(reinterpret_cast<const char*>(&command_msg[13]), payload_len);

  RobotCommandMsg rob_cmd;
  if (!DeserializeRobotCommandMsg(rob_i, rob_cmd)) {
    UART_PRINTF("[RobotComm:UdpComm]: Failed to deserialize robot command message\r\n");
  }
  UART_PRINTF(
      "[RobotComm:UdpComm]: Deserialized. Robot %d: vx=%0.3f, "
      "vy=%0.3f, omega=%0.3f, chargeVal=%0.3f, "
      "kickVal=%0.3f, dribblerVal=%0.3f\r\n",
      rob_cmd.id, rob_cmd.vx, rob_cmd.vy, rob_cmd.w, rob_cmd.chargeVal, rob_cmd.kickVal, rob_cmd.dribblerVal);
  robot.ReceiveCommand(rob_cmd);

  // Now sync the time
  if (!robot_time_synchronized) {
    int t = GetCurrentCalibratedTimeUs();
    robot_next_cycle_time =
        t - (t % NetworkTime::network_cycle_time) + NetworkTime::network_cycle_time;
    t = robot_next_cycle_time;
    robot_next_cycle_time = ToDeviceTime(robot_next_cycle_time, offset);
    UART_PRINTF("[Radio::ProcessRobotCommand]: Next cycle time = %u. host: %u\r\n",
                robot_next_cycle_time, t);

    robot_time_synchronized = true;
  }
  return true;
}

void Radio::PrepareRobotRadioMsg(uint8_t* msg, uint8_t msg_type, const std::string& payload) {
  int header_len = 13;

  // Time

  uint32_t t = GetCurrentTimeUs();
  msg[0] = (t >> 24) & 0xFF;
  msg[1] = (t >> 16) & 0xFF;
  msg[2] = (t >> 8) & 0xFF;
  msg[3] = (t >> 0) & 0xFF;

  // Offset
  int32_t t2_t1 = delta_t;
  msg[4] = (t2_t1 >> 24) & 0xFF;
  msg[5] = (t2_t1 >> 16) & 0xFF;
  msg[6] = (t2_t1 >> 8) & 0xFF;
  msg[7] = (t2_t1 >> 0) & 0xFF;

  // Type
  msg[8] = msg_type;

  // Destination id (0 for base station)
  msg[9] = 0;

  // TODO: Source ID

  int n = payload.size();

  if (n > (NetworkConfig::radio_msg_payload_size - header_len)) {
    UART_PRINTF(COLOR_RED "[PrepareRobotRadioMsg]: TOO BIG PAYLOAD" COLOR_RESET "\r\n");
    n = NetworkConfig::radio_msg_payload_size - header_len;
  }

  msg[10] = (static_cast<uint16_t>(n) >> 8) & 0xFF;
  msg[11] = static_cast<uint16_t>(n) & 0xFF;
  msg[12] = radio_msg_seq_id;

  std::memcpy(&msg[header_len], payload.data(), n);
  std::memset(&msg[header_len + n], 0, NetworkConfig::radio_msg_payload_size - header_len - n);
}

bool Radio::SendRadioMsg(uint8_t* msg) {
  uint8_t tx[NetworkConfig::radio_msg_size];
  frame_build(tx, radio_msg_seq_id++, msg);

  bool sent = (sx1280_tx_packet(tx, NetworkConfig::radio_msg_size) == 0);

  if (!sent) {
    sx1280_port_def.sx1280_fem_off();
    return false;
  }

  // Now wait for tx done irq
  uint32_t notification;
  xTaskNotifyWait(0,           // Don't clear bits on entry
                  UINT32_MAX,  // Clear all bits on exit
                  &notification, portMAX_DELAY);

  sx1280_port_def.sx1280_fem_off();

  if (notification & NetworkConfig::radio_tx_irq) return true;

  if (notification & NetworkConfig::radio_timeout_irq) {
    UART_PRINTF("[Radio::SendRadioMsg]: Timeout\r\n");
    return false;
  }

  UART_PRINTF(COLOR_RED "[SendRadioMsg]: BAD IRQ" COLOR_RESET "\r\n");

  return false;
}

bool Radio::ReceiveRadioMsg(uint8_t* msg, uint32_t end_time_us) {
  // Clear any stale notification that may have been left
  xTaskNotifyStateClear(NULL);
  ulTaskNotifyValueClear(NULL, UINT32_MAX);

  if (!sx1280_start_rx(end_time_us)) {
    sx1280_port_def.sx1280_fem_off();
    return false;
  }

  // times out (no notification arrived), return false so the slot is released.
  uint32_t remaining_us = (uint32_t)((int32_t)(end_time_us - GetCurrentTimeUs()));

  // TODO: Reduce this to be more accurate. In this case, if it misses its command, it will keep
  // on receiving next one
  TickType_t deadline_ticks = pdMS_TO_TICKS(remaining_us / 1000 + 3);

  uint32_t notification;
  if (xTaskNotifyWait(UINT32_MAX,  // Clear all stale bits on entry (belt-and-suspenders)
                      UINT32_MAX,  // Clear all bits on exit
                      &notification, deadline_ticks) == pdFALSE) {
    // The FreeRTOS wait itself timed out — no IRQ arrived in time.
    UART_PRINTF(COLOR_RED "[ReceiveRadioMsg]: Notification wait timed out %u" COLOR_RESET "\r\n",
                GetCurrentCalibratedTimeUs());
    sx1280_set_standby();
    return false;
  }

  if (notification & NetworkConfig::radio_rx_irq) {
    uint8_t n = 0;
    uint8_t rseq = 0;
    bool status = sx1280_poll_rx(rx, &n) && FrameParse(rx, &rseq, msg);
    return status;
  }

  if (notification & NetworkConfig::radio_timeout_irq) {
    UART_PRINTF("[Radio::ReceiveRadioMsg]: Timeout\r\n");
  }

  return false;
}