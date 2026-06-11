#include <string>

#include "FreeRTOS.h"
#include "Sx1280.h"
#include "TaskManager.h"
#include "cstring"
#include "gpio.h"
#include "main.h"
#include "Uart.h"
#include "W5500_conf.h"
#include "SystemConstants.h"

uint8_t buf[] = "Hello laptop\r\n";

// MCU: 192.168.1.100
// static? 
uint8_t host_ip[4] = {192, 168, 1, NetworkConfig::host_ip};

uint8_t recvBuf[NetworkConfig::udp_buffer_max_size]; 

void TaskManager::CommTask(void* argument) {
  socket(0, Sn_MR_UDP, 8081, 0);

  while (1) {
    // if(!W5500_send_buf_ethernet(0, buf, sizeof(buf) - 1, host_ip,NetworkConfig::host_listen_port)) {
    //   UART_PRINTF("[TaskManager::CommTask]: Send failed\r\n");
    // }
    // uart_printf("sent: %s\n", buf);

    if(!W5500_recv_buf_ethernet(0, NetworkConfig::host_listen_port, recvBuf, sizeof(recvBuf))) {
      // UART_PRINT("[TaskManager::CommTask]: Received failed\r\n");  
    }
    uart_printf("received: %s\r\n", recvBuf);

    vTaskDelay(2);  // TODO: proper conversion from ticks to ms
  }
}
