#include "Magnetometer.h"
#include "TaskManager.h"
#include "main.h"

MAG mag;

void TaskManager::MagnetometerTask(void* argument) {
  HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
  UART_PRINTF("[TaskManager::MagnetometerTask]: START CALIBRATION\r\n");
  mag.WhoAmI();
  mag.Init();
  UART_PRINTF("[TaskManager::MagnetometerTask]: START CALIBRATION\r\n");
  mag.Calibrate(30 * 1000);
  UART_PRINTF("[TaskManager::MagnetometerTask]: FINISH CALIBRATION\r\n");

  while (1) {
    mag.ReadMag();
    osDelay(300);
  }
}