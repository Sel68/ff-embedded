#include "Radio.h"

#include "RadioMsg.h"
#include "Sx1280.h"
#include "Sx1280Port.h"
#include "Timer.h"
#include "Timing.h"
#include "Uart.h"
#include "main.h"
#include "TaskManager.h"

extern uint8_t device_id;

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
    UART_PRINTF(
        "\r\n\r\n\r\n################## REGISTRATION START "
        "###################\r\n");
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

    // UART_PRINTF(COLOR_BLUE
    //             "\r\n\r\n\r\n\r\n######### [RunRobotScheduler]: [t: %d, "
    //             "t_host: %d, t_curr: %d] #########\r\n",
    //             t_start, ToHostTime(t_start, offset), GetCurrentTimeUs());
  }

  // 1. Receive beacon
  ReceiveBeacon(NetworkTime::beacon_time + NetworkTime::receive_offset);

  // 2. Wait until the next step
  uint32_t t = NetworkTime::GetRobotCommandStartTime(robot_current_cycle_time, device_id) -
               NetworkTime::receive_offset;
  // osDelayUntil(pdMS_TO_TICKS(t));
  WaitUntilUs(t);

  // {
  // UART_PRINTF(COLOR_BLUE
  // "[RunRobotScheduler]: ROBOT COMMANDS [t: %d, t_host: %d, t_curr: %d]" COLOR_RESET
  // "\r\n",
  // t, ToHostTime(t, offset), GetCurrentTimeUs());
  // }

  // 3. Robot commands
  ReceiveRobotCommand();

  // 4. Wait until the next step
  t = NetworkTime::GetRobotResponseStartTime(robot_current_cycle_time, device_id);
  // osDelayUntil(pdMS_TO_TICKS(t));
  WaitUntilUs(t);

  // {
  //   UART_PRINTF(COLOR_BLUE
  //               "[RunRobotScheduler]: ROBOT RESPONSES [t: %d, t_host: %d, t_curr: %d]"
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
  // UART_PRINTF("for next cycle. t_host now is %d. my cycle will be %d\r\n", t,
  // robot_next_cycle_time);
}

bool Radio::ReceiveRobotCommand(uint32_t timeout) {
  uint32_t t_now = GetCurrentTimeUs();
  uint32_t end_time = t_now + timeout + NetworkTime::receive_offset;
  while (t_now < end_time) {
    t_now = GetCurrentTimeUs();
    // uint32_t t_should = NetworkTime::GetRobotCommandStartTime(robot_current_cycle_time,
    // device_id); UART_PRINTF("[ReceiveRobotCommand]: t = %d (should be t = %d). gap t = %d\r\n",
    // t_now, t_should, t_now - t_should);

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

      return ProcessRobotCommand(command_msg);
    }
  }
  // UART_PRINTF(COLOR_RED "[ReceiveRobotCommand]: FAILED. t: %d" COLOR_RESET "\r\n",
  // GetCurrentTimeUs());
  sx1280_get_status();
  robot_time_synchronized = false;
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

bool Radio::ReceiveBeacon(uint32_t timeout) {
  uint8_t msg[NetworkConfig::radio_msg_payload_size + 1];
  int current_time = GetCurrentTimeUs();
  uint32_t end_time = current_time + timeout;

  while (GetCurrentTimeUs() < end_time) {
    // uint32_t t_should = NetworkTime::GetBeaconStartTime(robot_current_cycle_time);
    // uint32_t t = GetCurrentTimeUs();
    // UART_PRINTF("[ReceiveBeacon]: t = %d (should be t = %d). gap t = %d\r\n", t, t_should,
    // t - t_should);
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
      //             "[ReceiveBeacon]: Beacon received! (T1 = %d, T2 = %d) Time taken: %d"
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

bool Radio::ProcessRobotCommand(uint8_t* command_msg) {
  // uint32_t t1 = ((uint32_t)command_msg[0] << 24) | ((uint32_t)command_msg[1] << 16) |
  // ((uint32_t)command_msg[2] << 8) | ((uint32_t)command_msg[3]);
  offset = (static_cast<int32_t>(command_msg[4]) << 24) |
           (static_cast<int32_t>(command_msg[5]) << 16) |
           (static_cast<int32_t>(command_msg[6]) << 8) | (static_cast<int32_t>(command_msg[7]));

  uint16_t payload_len =
      (static_cast<uint16_t>(command_msg[10]) << 8) | static_cast<uint16_t>(command_msg[11]);

  std::string_view rob_i(reinterpret_cast<const char*>(&command_msg[13]), payload_len);

  RobotCommandMsg rob_cmd;
  if (!DeserializeRobotCommandMsg(rob_i, rob_cmd)) {
    UART_PRINTF("[RobotComm:UdpComm]: Failed to deserialize robot command message\r\n");
  }
  UART_PRINTF(
      "[RobotComm:UdpComm]: Deserialized. Robot %d: vx=%0.3f, "
      "vy=%0.3f, omega=%0.3f, camX=%0.3f, camY=%0.3f, camTheta=%0.3f, chargeVal=%0.3f, "
      "kickVal=%0.3f\r\n",
      rob_cmd.id, rob_cmd.vx, rob_cmd.vy, rob_cmd.w, rob_cmd.camX, rob_cmd.camY, rob_cmd.camTheta,
      rob_cmd.chargeVal, rob_cmd.kickVal);
  robot.ReceiveCommand(rob_cmd);

  // Update the global robot state with the new command
  robot.ReceiveCommand(rob_cmd);
  // offset *= -1;
  // SetTimeOffset(offset);
  // TODO: see the payload...
  uint32_t offset_diff = std::abs(offset - GetTimeOffset());
  if (robot_time_synchronized && offset_diff > NetworkTime::time_offset_diff_thresh) {
    UART_PRINTF(COLOR_RED "[ReceiveRobotCommand]: TIME OFFSET DIFFERENCE" COLOR_RESET "\r\n");
    robot_time_synchronized = false;
    return false;
  }

  // UART_PRINTF("change in offset: %d\r\n", (offset - GetTimeOffset()));
  UpdateTimeOffset(offset, !robot_time_synchronized);

  // UART_PRINTF(COLOR_GREEN "[ReceiveRobotCommand]: T1 = %d. Offset: %d. offset: %d" COLOR_RESET
  // "\r\n",
  // t1, offset, GetTimeOffset());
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

  int n = payload.size();

  if (n > (NetworkConfig::radio_msg_payload_size - header_len)) {
    UART_PRINTF(COLOR_RED "[PrepareRobotRadioMsg]: TOO BIG PAYLOAD\r\n");
    n = NetworkConfig::radio_msg_payload_size - header_len;
  }

  msg[10] = (static_cast<uint16_t>(n) >> 8) & 0xFF;
  msg[11] = static_cast<uint16_t>(n) & 0xFF;
  msg[12] = radio_msg_seq_id;

  std::memcpy(&msg[header_len], payload.data(), n);
  std::memset(&msg[header_len + n], 0, NetworkConfig::radio_msg_payload_size - header_len - n);

  // UART_PRINTF("[PrepareRobotRadioMsg]: T: %d\r\n", t);
}

bool Radio::SendRadioMsg(uint8_t* msg) {
  uint8_t tx[NetworkConfig::radio_msg_size];
  frame_build(tx, radio_msg_seq_id++, msg);

  // uint32_t t_start = GetCurrentTimeUs();
  // UART_PRINTF("[SendRadioMsg]: t = %d\r\n", t_start);

  bool sent = (sx1280_tx_packet(tx, NetworkConfig::radio_msg_size) == 0);

  if (!sent) {
    sx1280_port_def.sx1280_fem_off();
    return false;
  }

  // UART_PRINTF("[SendRadioMsg]: Sent. t = %d\r\n", GetCurrentTimeUs());

  // Now wait for tx done irq
  uint32_t notification;
  xTaskNotifyWait(0,           // Don't clear bits on entry
                  UINT32_MAX,  // Clear all bits on exit
                  &notification, portMAX_DELAY);

  sx1280_port_def.sx1280_fem_off();

  if (notification & NetworkConfig::radio_tx_irq) return true;

  if (notification & NetworkConfig::radio_timeout_irq) {
    // UART_PRINTF("[SendRadioMsg]: Timeout\r\n");
    return false;
  }

  UART_PRINTF(COLOR_RED "[SendRadioMsg]: BAD IRQ" COLOR_RESET "\r\n");

  return false;
}

bool Radio::ReceiveRadioMsg(uint8_t* msg, uint32_t timeout) {
  // Clear any stale notification that may have been left
  xTaskNotifyStateClear(NULL);
  ulTaskNotifyValueClear(NULL, UINT32_MAX);

  if (!sx1280_start_rx(timeout)) {
    UART_PRINTF(COLOR_RED "[ReceiveRadioMsg]: Couldn't Start RX" COLOR_RESET "\r\n");
    GPIO_PinState s = HAL_GPIO_ReadPin(RADIO_BUSY_GPIO_Port, RADIO_BUSY_Pin);
    UART_PRINTF("busy peek 2: %d\r\n", (int)s);
    if (__HAL_GPIO_EXTI_GET_FLAG(RADIO_IRQ_Pin)) {
      UART_PRINTF("edge latched, ISR not running\r\n");
    }
    osDelay(pdMS_TO_TICKS(1000));
    sx1280_clear_irq(0xFFFF);
    sx1280_first_contact();  // SX_RESET pulse
    sx1280_config_gfsk();
    return false;
  }

  // use deadline_ticks instead of portMAX_DELAY.
  // portMAX_DELAY would block the task forever if the IRQ is never delivered
  
  // times out (no notification arrived), return false so the slot is released.
  uint32_t remaining_us = (uint32_t)((int32_t)(timeout - GetCurrentTimeUs()));
  TickType_t deadline_ticks = pdMS_TO_TICKS(remaining_us / 1000 + 2);

  uint32_t notification;
  if (xTaskNotifyWait(UINT32_MAX,   // Clear all stale bits on entry (belt-and-suspenders)
                      UINT32_MAX,   // Clear all bits on exit
                      &notification,
                      deadline_ticks) == pdFALSE) {
    // The FreeRTOS wait itself timed out — no IRQ arrived in time.
    UART_PRINTF("[ReceiveRadioMsg]: Notification wait timed out\r\n");
    return false;
  }

  if (notification & NetworkConfig::radio_rx_irq) {
    uint8_t rx[NetworkConfig::radio_msg_size];
    uint8_t n = 0;
    uint8_t rseq = 0;
    bool status = sx1280_poll_rx(rx, &n) && FrameParse(rx, &rseq, msg);
    return status;
  }

  if (notification & NetworkConfig::radio_timeout_irq) {
    // UART_PRINTF("[ReceiveRadioMsg]: Timeout\r\n");
  }

  return false;
}