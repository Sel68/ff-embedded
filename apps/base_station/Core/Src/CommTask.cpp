#include <string>

#include "FreeRTOS.h"
#include "TaskManager.h"
#include "cstring"
#include "gpio.h"
#include "main.h"

#define UDP_MESSAGE_MAX_SIZE 1024

// 192.168.1.101:8080
static uint8_t host_ip[4] = {192, 168, 1, 101};
static uint16_t host_port = 8080;

#define UDP_BUFFER_SIZE 1024
static uint8_t rx_buffer[UDP_BUFFER_SIZE];

void SendUDPMessage(const std::string& message) {
  if (message.size() < UDP_MESSAGE_MAX_SIZE) {
    sendto(0, const_cast<uint8_t*>(reinterpret_cast<const uint8_t*>(message.data())),
           message.size(), host_ip, host_port);
    UART_PRINTF("[SendUDPResponse]: Sending message length: %lu\r\n", message.size());

  } else {
    UART_PRINT("[SendUDPMessage]: WARNING! Message too long.\r\n");
  }
}
void ProcessUdpMessage(const uint8_t* payload, int len) {
  UART_PRINTF("[TaskManager::CommTask]: Received through UDP message: %s\n", rx_buffer);
}


void UdpReceive() {
  int32_t received_size;
  switch (getSn_SR(0)) {
    case SOCK_UDP: {
      received_size = getSn_RX_RSR(0);
      if (received_size > 0) {
        memset(rx_buffer, 0, UDP_BUFFER_SIZE);
        received_size = recvfrom(0, rx_buffer, received_size, host_ip, &host_port);
        if (received_size > 0) {
          ProcessUdpMessage(rx_buffer, received_size);
        }
      }
      break;
    }
    case SOCK_CLOSED:
      UDPServerInit();
      break;
    default:
      UART_PRINT("[UdpReceive]: Warning! Socket not open\r\n");
      break;
  }
}

void TaskManager::CommTask(void* argument) {
  // UNUSED(argument);
  int count = 0;
  while (1) {
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    // UART_PRINTF("[TaskManager::CommTask]: A Sent message at %d\r\n", GetCurrentTimeSTM());
    // std::string message = "[TaskManager::CommTask]: UDP Message" + std::to_string(count) +
    // "\r\n";
    // ++count;
    UdpReceive();
    // UART_PRINTF("[TaskManager::CommTask]: B Sent message at %d\r\n", GetCurrentTimeSTM());
    vTaskDelay(500);  // TODO: proper conversion from ticks to ms
  }
}
