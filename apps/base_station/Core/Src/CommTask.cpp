#include "FreeRTOS.h"
#include "TaskManager.h"
#include "gpio.h"
#include "main.h"

void TaskManager::CommTask(void* argument) {
  // UNUSED(argument);
  int count = 0;
  while (1) {
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    UART_PRINTF("Hello %d\r\n", count++);
    vTaskDelay(500);
  }
}
