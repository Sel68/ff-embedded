#include <string>

#include "FreeRTOS.h"
#include "Sx1280.h"
#include "SystemConstants.h"
#include "TaskManager.h"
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

void BeaconStep() {}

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
  static uint8_t rseq = 0;
  for (int i = 0; i < SystemConstants::num_robots; ++i) {
    rseq++;
    std::string msg =
        "Message from robot. I want to write a really long message to test the stuff in its most "
        "available capacity. and more longer";
    UART_PRINTF("msg size %d\r\n", msg.length());
    frame_build(tx, rseq, msg.c_str()); /* echo the same seq */
    if (sx1280_tx_packet(tx, NetworkConfig::radio_msg_size) == 0) {
      UART_PRINTF(COLOR_GREEN "[RobotCommandStep]: Sent to robot %d" COLOR_RESET "\r\n", i);
    } else {
      UART_PRINTF(
          COLOR_RED "[RobotCommandStep]: FAILED TRANSMISSION TO ROBOT %d" COLOR_RESET "\r\n", i);
    }

    osDelay(10);
  }
}

void RobotResponseStep() {
  uint8_t rx[NetworkConfig::radio_msg_size];
  uint8_t n = 0;
  uint8_t crc = 0;
  uint8_t rseq = 0;
  char msg[NetworkConfig::radio_msg_payload_size + 1];

  sx1280_start_rx();

  // for (int i = 0; i < SystemConstants::num_robots; ++i) {
  bool received = sx1280_rx_wait(rx, &n, 500);
  if (received) {
    bool parsed = frame_parse(rx, &rseq, msg);
    if (parsed) UART_PRINTF("[RobotResponseStep]: Received [seq=%u]: Message: %s\r\n", rseq, msg);
  }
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
      RobotCommandStep();

      osDelay(1000);
    }

    if (device_id != 0) {
      UART_PRINTF(COLOR_BLUE "\r\n[TaskManager::CommTask]: Cycle %d" COLOR_RESET "\r\n", ++cycle);
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
      /******************* ROBOT COMMS *********************/
      RobotResponseStep();
    }
  }
}
