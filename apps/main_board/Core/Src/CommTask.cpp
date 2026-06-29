#include <string>

#include "FreeRTOS.h"
#include "semphr.h"
#include "NetworkConfig.h"
#include "RobotComm.h"
#include "Sx1280.h"
#include "SystemConstants.h"
#include "TaskManager.h"

uint8_t device_id = DEVICE_ID;

// static_assert(device_id != 0 && "DEVICE ID OF ROBOT CANNOT BE ZERO\r\n");

extern volatile bool is_waiting;
extern volatile bool sx1280_rx_irq;
extern SemaphoreHandle_t sx1280_rx_sem;
extern SemaphoreHandle_t sx1280_tx_sem;
extern SemaphoreHandle_t sx1280_irq_sem;

void TaskManager::CommTask(void* argument) {
  sx1280_rx_sem = xSemaphoreCreateBinary();
  sx1280_tx_sem = xSemaphoreCreateBinary();

  sx1280_first_contact();
  if (sx1280_config_gfsk() != 0) {
    UART_PRINTF(COLOR_RED "[TaskManager::CommTask]: Failed GFSK config" COLOR_RESET "\r\n");
  }

  while (1) {
    RunRobotScheduler();
  }
}

void TaskManager::CommInterruptTask(void* argument) {
  sx1280_irq_sem = xSemaphoreCreateBinary();
  uint16_t irq = 0;

  while (1) {
    // Drop any stale given
    xSemaphoreTake(sx1280_irq_sem, 0);  // drop any stale 'give'

    // Wait for interrupt
    if (xSemaphoreTake(sx1280_irq_sem, portMAX_DELAY) != pdTRUE) {
      UART_PRINTF(COLOR_RED "[TaskManager::CommInterruptTask]: ERROR! ENDING!!!" COLOR_RESET
                            "\r\n");
      continue;
    }

  }
}