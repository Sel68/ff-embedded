#include "TaskManager.h"
#include "Uart.h"

void TaskManager::DefaultTask(void* argument) {
  for (;;) {
    uint8_t byte;
    if (HAL_UART_Receive(&huart4, &byte, 1, 50) == HAL_OK) {
      UART_TX_Send(&byte, 1);
    }
    // osDelay(pdMS_TO_TICKS(1));
  }
}