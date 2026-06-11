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

uint8_t buf[] = "Hello laptop\r\n";

// MCU: 192.168.1.100
// static?
uint8_t host_ip[4] = {192, 168, 1, NetworkConfig::host_ip};

uint8_t recvBuf[NetworkConfig::udp_buffer_max_size];

void BeaconStep() {}

void HostStep() {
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
  uint8_t tx[32];
  uint8_t rseq = 0;
  for (int i = 0; i < SystemConstants::num_robots; ++i) {
    rseq++;
    std::string msg = "Message from robot " + std::to_string(i);
    frame_build(tx, rseq, msg.c_str()); /* echo the same seq */
    sx1280_tx_packet(tx, 32);
  }
}

void RobotResponseStep() {
  sx1280_start_rx();

  for (int i = 0; i < SystemConstants::num_robots; ++i) {
    uint8_t rx[32];
    uint8_t n = 0;
    uint8_t crc = 0;
    uint8_t rseq = 0;
    char msg[29];

    if (sx1280_poll_rx(rx, &n, &crc) && frame_parse(rx, &rseq, msg)) {
      UART_PRINTF("[RobotResponseStep]: Received [seq=%u]: Message: %s\r\n", rseq, msg);

      sx1280_start_rx();
    }
  }
}

void UDPInit() { socket(0, Sn_MR_UDP, NetworkConfig::base_station_listen_port, 0); }

void TaskManager::CommTask(void* argument) {
  // InitSx1280();
  // InitW5500();

  sx1280_first_contact();
  sx1280_config_gfsk();

  while (1) {
    BeaconStep();
    RobotResponseStep();
    HostStep();
    RobotCommandStep();
  }
}
