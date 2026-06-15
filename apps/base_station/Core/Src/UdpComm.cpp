#include "UdpComm.h"

#include "NetworkConfig.h"
#include "Uart.h"
#include "w5500_port.h"

uint8_t host_ip[4] = {192, 168, 1, NetworkConfig::host_ip};
uint8_t recvBuf[NetworkConfig::udp_buffer_max_size];

void UDPInit() { socket(0, Sn_MR_UDP, NetworkConfig::base_station_listen_port, 0); }

void HostStep() {
  uint8_t buf[] = "hello from base station\r\n";
  // 1. Send ready to the host
  if (!W5500_send_buf_ethernet(0, buf, sizeof(buf) - 1, host_ip,
                               NetworkConfig::host_listen_port)) {
    UART_PRINTF("[TaskManager::CommTask]: Send failed\r\n");
  }
  UART_PRINTF("sent: %s\n", buf);

  // 2. Receive data from the host
  if (!W5500_recv_buf_ethernet(0, NetworkConfig::host_listen_port, recvBuf, sizeof(recvBuf))) {
    // UART_PRINT("[TaskManager::CommTask]: Received failed\r\n");
  }
  UART_PRINTF("received: %s\r\n", recvBuf);
}