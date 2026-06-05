#include "FreeRTOS.h"
#include "TaskManager.h"
#include "gpio.h"
#include "main.h"

void TaskManager::CommTask(void* argument) {
  // UNUSED(argument);
  char data[] = "hello";
  while (1) {
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    HAL_UART_Transmit(&huart2, (uint8_t*)data, sizeof(data), 1000);
    vTaskDelay(500);
  }
}
