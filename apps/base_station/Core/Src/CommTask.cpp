#include <string>

#include "FreeRTOS.h"
#include "NetworkConfig.h"
#include "Sx1280.h"
#include "SystemConstants.h"
#include "TaskManager.h"
#include "Timing.h"
#include "Uart.h"
#include "W5500_conf.h"
#include "cstring"
#include "gpio.h"
#include "main.h"

// TODO: Remove when robot code is moved to main board
uint8_t device_id = 1;

// MCU: 192.168.1.100
// static?
uint8_t host_ip[4] = {192, 168, 1, NetworkConfig::host_ip};

uint8_t recvBuf[NetworkConfig::udp_buffer_max_size];

static uint8_t radio_msg_seq_id = 0;

void HostStep() {
  uint8_t buf[] = "hello from base station\r\n";
  // 1. Send ready to the host
  if (!W5500_send_buf_ethernet(0, buf, sizeof(buf) - 1, host_ip,
                               NetworkConfig::host_listen_port)) {
    UART_PRINTF("[TaskManager::CommTask]: Send failed\r\n");
  }
  uart_printf("sent: %s\n", buf);

  // 2. Receive data from the host
  if (!W5500_recv_buf_ethernet(0, NetworkConfig::host_listen_port, recvBuf, sizeof(recvBuf))) {
    // UART_PRINT("[TaskManager::CommTask]: Received failed\r\n");
  }
  uart_printf("received: %s\r\n", recvBuf);
}

void RobotCommandStep() {
  uint8_t tx[NetworkConfig::radio_msg_size];
  for (int i = 0; i < SystemConstants::num_robots; ++i) {
    std::string msg =
        "Message from robot. I want to write a really long message to test the stuff in its most "
        "available capacity. and more longer";
    UART_PRINTF("msg size %d\r\n", msg.length());
    // frame_build(tx, rseq, msg.c_str()); /* echo the same seq */
    if (sx1280_tx_packet(tx, NetworkConfig::radio_msg_size) == 0) {
      UART_PRINTF(COLOR_GREEN "[RobotCommandStep]: Sent to robot %d" COLOR_RESET "\r\n", i);
    } else {
      UART_PRINTF(
          COLOR_RED "[RobotCommandStep]: FAILED TRANSMISSION TO ROBOT %d" COLOR_RESET "\r\n", i);
    }

    osDelay(10);
  }
}

void PrepareRadioMessage(uint8_t* msg) {
  uint32_t t_host = GetCurrentCalibratedTimeSTM();
  msg[0] = (t_host >> 24) & 0xFF;
  msg[1] = (t_host >> 16) & 0xFF;
  msg[2] = (t_host >> 8) & 0xFF;
  msg[3] = (t_host >> 0) & 0xFF;
  UART_PRINTF("sending %d\r\n", t_host);
}

void SendBeaconStep() {
  uint8_t tx[NetworkConfig::radio_msg_size];
  uint8_t msg[NetworkConfig::radio_msg_payload_size];
  PrepareRadioMessage(msg);
  frame_build(tx, radio_msg_seq_id, msg);
  if (sx1280_tx_packet(tx, NetworkConfig::radio_msg_size) == 0) {
    UART_PRINTF(COLOR_GREEN "[SendBeaconStep]: Sent beacon at t %d" COLOR_RESET "\r\n",
                GetCurrentCalibratedTimeSTM());
  } else {
    UART_PRINTF(COLOR_RED "[RobotCommandStep]: FAILED TRANSMISSION TO ROBOT" COLOR_RESET "\r\n");
  }
}

/*
  BaseStation                   6 Robots

  1. Beacon [0, 10]                 RECEIVE
  2. All robot commands
      [10, 20] r1                [10, 80] ===>
      [20, 30] R2
      [30, 40] r3
      [50, 60] R4
      [60, 70] R5
      [70, 80] R6
  3. All robot response


*/

bool ReceiveBeaconStep() {
  uint8_t rx[NetworkConfig::radio_msg_size];
  uint8_t n = 0;
  uint8_t crc = 0;
  uint8_t rseq = 0;
  uint8_t msg[NetworkConfig::radio_msg_payload_size + 1];
  sx1280_start_rx();
  bool received = sx1280_rx_wait(rx, &n, 500);
  if (received) {
    bool parsed = frame_parse(rx, &rseq, msg);
    if (parsed) UART_PRINTF("[RobotResponseStep]: Received [seq=%u]: Message: \r\n", rseq);

    for (int i = 0; i < NetworkConfig::radio_msg_payload_size + 1; ++i) {
      UART_PRINTF("%02x ", msg[i]);
    }
    UART_PRINTF("\r\n");
    uint32_t t_host = ((uint32_t)msg[0] << 24) | ((uint32_t)msg[1] << 16) |
                      ((uint32_t)msg[2] << 8) | ((uint32_t)msg[3]);
    UART_PRINTF("time is %d\r\n", t_host);
    return true;
  }
  return false;
}

void RobotResponseStep() {
  uint8_t rx[NetworkConfig::radio_msg_size];
  uint8_t n = 0;
  uint8_t crc = 0;
  uint8_t rseq = 0;
  uint8_t msg[NetworkConfig::radio_msg_payload_size + 1];

  sx1280_start_rx();

  // for (int i = 0; i < SystemConstants::num_robots; ++i) {
  bool received = sx1280_rx_wait(rx, &n, 500);
  if (received) {
    bool parsed = frame_parse(rx, &rseq, msg);
    if (parsed) UART_PRINTF("[RobotResponseStep]: Received [seq=%u]: Message: %s\r\n", rseq, msg);
  }
}

void AttemptRegistration() {
  uint32_t next_cycle_start_time = GetCurrentTimeSTM();
  UART_PRINTF(COLOR_BLUE "[AttemptRegistration]: New cycle [t: %d, t_host: ]" COLOR_RESET "\r\n",
              next_cycle_start_time);
  osDelayUntil(next_cycle_start_time);

  // 1. Receive Beacon
  if (!ReceiveBeaconStep()) return;

  // 2. Wait until this robot responds
  UART_PRINTF(COLOR_BLUE "[AttemptRegistration]:  [t: %d, t_host: ]" COLOR_RESET "\r\n",
              next_cycle_start_time);
  osDelayUntil(NetworkConfig::GetRobotResponseStartTime(next_cycle_start_time, device_id));

  // 2. Beacon is received. Send response
  if (!ReceiveBeaconStep()) return;
}

void UDPInit() { socket(0, Sn_MR_UDP, NetworkConfig::base_station_listen_port, 0); }

void TaskManager::CommTask(void* argument) {
  // InitSx1280();
  // InitW5500();

  sx1280_first_contact();
  if (sx1280_config_gfsk() != 0) {
    UART_PRINTF(COLOR_RED "[TaskManager::CommTask]: Failed GFSK config");
  }

  int cycle = 0;

  while (1) {
    if (device_id == 0) {
      /******************** BASE STATION COMMS *************/
      UART_PRINTF(COLOR_BLUE "\r\n[TaskManager::CommTask]: Cycle %d" COLOR_RESET "\r\n", ++cycle);
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
      // BeaconStep();
      // RobotResponseStep();
      // HostStep();
      // RobotCommandStep();

      SendBeaconStep();

      osDelay(NetworkConfig::network_cycle_time);
    }

    if (device_id != 0) {
      UART_PRINTF(COLOR_BLUE "\r\n[TaskManager::CommTask]: Cycle %d" COLOR_RESET "\r\n", ++cycle);
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
      /******************* ROBOT COMMS *********************/
      AttemptRegistration();

      osDelay(10);

      // RobotResponseStep();
    }
  }
}
