#include "FreeRTOS.h"
#include "TaskManager.h"
#include "gpio.h"
#include "main.h"

void TaskManager::CommTask(void* argument) {
  // UNUSED(argument);
  while (1) {
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    vTaskDelay(500);
  }
}
