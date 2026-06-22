#include <string>
#include "FreeRTOS.h"
#include "semphr.h"
#pragma message("semphr included")
#include "NetworkConfig.h"
#include "RobotComm.h"
#include "Sx1280.h"
#include "SystemConstants.h"
#include "TaskManager.h"

uint8_t device_id = 1;

extern SemaphoreHandle_t sx1280_rx_sem;
extern SemaphoreHandle_t sx1280_tx_sem;

void TaskManager::CommTask(void* argument) {

  sx1280_rx_sem = xSemaphoreCreateBinary();
  sx1280_tx_sem = xSemaphoreCreateBinary();

  sx1280_first_contact();
  if (sx1280_config_gfsk() != 0) {
    UART_PRINTF(COLOR_RED "[TaskManager::CommTask]: Failed GFSK config");
  }

  while (1) {

    if (device_id != 0) {
      RunRobotScheduler();
    }

  }
}
