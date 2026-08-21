#include "BaseStationComm.h"

#include <cmath>
#include <string>

#include "Sx1280.h"
#include "TaskManager.h"
#include "Uart.h"

bool time_synchronized = false;
uint32_t current_cycle_time = 0;
int32_t device_offset[SystemConstants::num_robots + 1] = {0};
std::array<std::string_view, SystemConstants::num_robots + 1> rob_cmd_ser;

bool add_num = true;

void RunBaseStationScheduler() {
  if (!time_synchronized) {
    uint32_t a = NetworkTime::network_cycle_time;
    uint32_t b = GetCurrentTimeUs();
    // TODO: Make it start from proper next 1000th step
    current_cycle_time = b + (a - (b % a));
    UART_PRINTF("a = %u, b = %u, will run cycle at: %u\r\n", a, b, current_cycle_time);
    time_synchronized = true;
    return;
  }

  device_offset[0] = 0;
  uint32_t t = current_cycle_time;

  // 1. Wait until the current cycle time
  WaitUntilUs(t);

  {
    UART_PRINTF(COLOR_BLUE
                "\r\n\r\n[RunBaseStationScheduler]: NEW CYCLE. BEACON [t: %u, t_host: TODO, "
                "t_curr: %u]" COLOR_RESET "\r\n",
                t, GetCurrentTimeUs());
  }

  // 2. Send beacon
  SendBeacon();

  // 3. Wait until the next step
  t = NetworkTime::GetUdpStartTime(current_cycle_time);
  WaitUntilUs(t);

  {
    UART_PRINTF(COLOR_BLUE
                "[RunBaseStationScheduler]: UDP [t: %u, t_host: TODO, t_curr: %u]" COLOR_RESET
                "\r\n",
                t, GetCurrentTimeUs());
  }

  // 4.
  UdpComm();

  // 5. Wait until the next step
  t = NetworkTime::GetRobotCommandStartTime(current_cycle_time);
  WaitUntilUs(t);

  {
    UART_PRINTF(
        COLOR_BLUE
        "[RunBaseStationScheduler]: ROBOT COMMANDS [t: %u, t_host: TODO, t_curr: %u]" COLOR_RESET
        "\r\n",
        t, GetCurrentTimeUs());
  }

  // 6.
  SendRobotCommands();

  // 5. Wait until the next step
  t = NetworkTime::GetRobotResponseStartTime(current_cycle_time - NetworkTime::receive_offset);
  WaitUntilUs(t);

  {
    UART_PRINTF(
        COLOR_BLUE
        "[RunBaseStationScheduler]: ROBOT RESPONSES [t: %u, t_host: TODO, t_curr: %u]" COLOR_RESET
        "\r\n",
        t, GetCurrentTimeUs());
  }

  // 7.
  GetRobotResponses();

  // 8. Next cycle
  uint32_t next_cycle_time = current_cycle_time + NetworkTime::network_cycle_time;
  current_cycle_time = next_cycle_time;

  // Edge case when uint32_t overflows
  if (current_cycle_time + NetworkTime::network_cycle_time >= INT32_MAX) {
    TIM2->CNT = 0;
    UART_PRINTF(COLOR_RED "Current Cycle Time %u, Next %u" COLOR_RESET "\r\n", current_cycle_time,
                current_cycle_time + NetworkTime::network_cycle_time);
    time_synchronized = false;
    add_num = false;
  }
}

uint8_t recvBuf[NetworkConfig::udp_buffer_max_size];

void UdpComm() {
  // Check link
  if (wizphy_getphylink() != PHY_LINK_ON) {
    UART_PRINTF(COLOR_RED "[UdpComm]: ETHERNET NOT CONNECTED!!!" COLOR_RESET "\r\n");
    return;
  }

  // 1. Send ready to the host
  uint8_t buf[] = "ready";
  if (!W5500_send_buf_ethernet(0, buf, sizeof(buf) - 1, NetworkConfig::host_ip,
                               NetworkConfig::host_port)) {
    UART_PRINTF(COLOR_RED
                "[TaskManager::CommTask]: Send failed. CHECK ETHERNET CONNECTION" COLOR_RESET
                "\r\n");
  }
  UART_PRINTF("sent: %s. t_curr: %u\n", buf, GetCurrentTimeUs());
  osDelay(pdMS_TO_TICKS(1));

  // 2. Receive data from the host
  uint16_t len = sizeof(recvBuf);
  int retries = 0;
  while (!W5500_recv_buf_ethernet(0, NetworkConfig::host_ip, NetworkConfig::host_port, recvBuf,
                                  len)) {
    UART_PRINTF("[TaskManager::CommTask]: Received failed. Try again. t_curr: %u\r\n",
                GetCurrentTimeUs());
    osDelay(pdMS_TO_TICKS(1));
    retries++;
    if (retries > 1) {
      UART_PRINTF("[TaskManager::CommTask]: Received failed. Exiting. t_curr: %u\r\n",
                  GetCurrentTimeUs());
      return;
    }
  }

  const uint8_t* ptr = recvBuf;
  for (int i = 1; i <= SystemConstants::num_robots; ++i) {
    uint16_t len = 0;
    memcpy(&len, ptr, sizeof(len));
    ptr += sizeof(len);
    rob_cmd_ser[i] = std::string_view(reinterpret_cast<const char*>(ptr), len);
    ptr += len;
  }

  UART_PRINTF("\r\n[TaskManager::CommTask]: Received: %s\r\n", recvBuf);
}

void SendBeacon() {
  uint8_t msg[NetworkConfig::radio_msg_payload_size];
  PrepareBaseStationRadioMsg(msg, (uint8_t)RadioMsgType::BEACON);
  if (SendRadioMsg(msg)) {
    UART_PRINTF(COLOR_GREEN "[SendBeacon]: Sent beacon at t %u" COLOR_RESET "\r\n",
                GetCurrentCalibratedTimeUs());
  } else {
    UART_PRINTF(COLOR_RED "[SendBeacon]: FAILED BEACON TRANSMISSION" COLOR_RESET "\r\n");
  }
}

void ProcessRobotResponse(uint8_t* msg, uint8_t robot_id) {
  uint32_t t4 = GetCurrentCalibratedTimeUs();

  uint32_t t3 = ((uint32_t)msg[0] << 24) | ((uint32_t)msg[1] << 16) | ((uint32_t)msg[2] << 8) |
                ((uint32_t)msg[3]);

  int32_t t2_t1 = (static_cast<int32_t>(msg[4]) << 24) | (static_cast<int32_t>(msg[5]) << 16) |
                  (static_cast<int32_t>(msg[6]) << 8) | (static_cast<int32_t>(msg[7]));
  int32_t t4_t3 = t4 - t3;

  int32_t a = t4_t3;
  int32_t b = -t2_t1;

  int32_t offset = (a & b) + ((a ^ b) >> 1);  // (t4_t3 + t2_t1) / 2;

  device_offset[robot_id] = offset;
}

uint8_t response_msg[NetworkConfig::radio_msg_payload_size + 1];

void GetRobotResponses() {
  for (int i = 1; i <= SystemConstants::num_robots; ++i) {
    // 1. Wait until this robot's command start time
    uint32_t t = NetworkTime::GetRobotResponseStartTime(current_cycle_time, i) -
                 NetworkTime::receive_offset;
    uint32_t timeout = t + NetworkTime::robot_response_time;

    WaitUntilUs(t);

    // 2. Receive response from this robot
    if (ReceiveRadioMsg(response_msg, timeout)) {
      if (response_msg[8] != 2) {
        UART_PRINTF("not a response msg: type %u\r\n", response_msg[8]);
        continue;
      }
      uint32_t t3 = ((uint32_t)response_msg[0] << 24) | ((uint32_t)response_msg[1] << 16) |
                    ((uint32_t)response_msg[2] << 8) | ((uint32_t)response_msg[3]);

      UART_PRINTF(COLOR_GREEN
                  "[GetRobotResponses]: Response from robot %d. T3: %u (t_curr %u)" COLOR_RESET
                  "\r\n",
                  i, t3, GetCurrentTimeUs());
      ProcessRobotResponse(response_msg, i);
    } else {
      UART_PRINTF(COLOR_RED "[GetRobotResponses]: FAILED RESPONSE OF ROBOT %d. t = %u" COLOR_RESET
                            "\r\n",
                  i, GetCurrentTimeUs());
      // device_offset[i] = 0;
    }
  }
}

void SendRobotCommands() {
  uint8_t msg[NetworkConfig::radio_msg_payload_size];
  for (int i = 1; i <= SystemConstants::num_robots; ++i) {
    // 1. Wait until this robot's command start time
    // UART_PRINTF("[SendRobotCommands]: time is %d \r\n", GetCurrentCalibratedTimeUs());
    uint32_t t = NetworkTime::GetRobotCommandStartTime(current_cycle_time, i);

    WaitUntilUs(t);

    // 2. Send command to this robot
    // std::string payload = "Message from robot " + std::to_string(i); // TODO: actual command
    // serialized UART_PRINTF("[SendRobotCommands]: time is %d\r\n",
    // GetCurrentCalibratedTimeUs());
    PrepareBaseStationRadioMsg(msg, (uint8_t)RadioMsgType::COMMAND, i, rob_cmd_ser[i]);
    if (SendRadioMsg(msg)) {
      UART_PRINTF(COLOR_GREEN "[SendRobotCommands]: Sent to robot %d" COLOR_RESET "\r\n", i);
    } else {
      UART_PRINTF(
          COLOR_RED "[SendRobotCommands]: FAILED TRANSMISSION TO ROBOT %d" COLOR_RESET "\r\n", i);
    }
  }
}