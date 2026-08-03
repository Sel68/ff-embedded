#include <string>

#include "FreeRTOS.h"
#include "NetworkConfig.h"
#include "Sx1280.h"
#include "SystemConstants.h"
#include "TaskManager.h"

// static_assert(device_id != 0 && "DEVICE ID OF ROBOT CANNOT BE ZERO\r\n");

void TaskManager::CommTask(void* argument) {
  robot.radio.Init();

  while (1) {
    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
    robot.radio.RunRobotScheduler();
    // UBaseType_t wordsRemaining = uxTaskGetStackHighWaterMark(nullptr);
    // UART_PRINTF("Stack remaining: %lu words\r\n", wordsRemaining);
  }
}

void TaskManager::CommInterruptTask(void* argument) {
  uint16_t irq = 0;

  while (1) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    // 1. Get interrupt status from the chip
    irq = sx1280_get_irq();
    // UART_PRINTF("[TaskManager::CommInterruptTask]: irq value: %02x\r\n", irq);
    sx1280_clear_irq(0xFFFF);
    // do NOT call sx1280_fem_off() here.
    // CommInterruptTask does not know whether a TX or RX was in flight.
    // Turning the FEM off unconditionally here races with SendRadioMsg/ ReceiveRadioMsg
    
    // Already in RX?
    sx1280_get_mode();
    // UART_PRINTF("[TaskManager::CommInterruptTask]: current status: %2x\r\n", sx1280_get_mode());

    // 1. TIMEOUT
    if (irq & SX1280_IRQ_RX_TX_TIMEOUT) {
      UART_PRINTF(COLOR_RED "[TaskManager::CommInterruptTask]: TIMEOUT. t: %d" COLOR_RESET "\r\n",
                  GetCurrentTimeUs());
      xTaskNotify(comm_task_handle, NetworkConfig::radio_timeout_irq, eSetBits);
      continue;
    }

    // 2. RX
    if (irq & SX1280_IRQ_RX_DONE) {
      if (irq & SX1280_IRQ_CRC_ERROR)
        UART_PRINTF(COLOR_RED "[TaskManager::CommInterruptTask]: RX has crc error" COLOR_RESET
                              "\r\n");
      xTaskNotify(comm_task_handle, NetworkConfig::radio_rx_irq, eSetBits);
    }

    // 3. TX
    if (irq & SX1280_IRQ_TX_DONE) {
      xTaskNotify(comm_task_handle, NetworkConfig::radio_tx_irq, eSetBits);
    }
  }
}

BaseType_t higher_priority_task_worken = pdFALSE;

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  if (GPIO_Pin == RADIO_IRQ_Pin) {  // TX, RX, TIMEOUT
    vTaskNotifyGiveFromISR(TaskManager::comm_interrupt_task_handle, &higher_priority_task_worken);
  } else if (GPIO_Pin == RADIO_BUSY_Pin) {  // BUSY
    if (robot.radio.chip_busy_sem)
      xSemaphoreGiveFromISR(robot.radio.chip_busy_sem, &higher_priority_task_worken);
  } else {
    UART_PRINTF(COLOR_RED "[TaskManager::CommInterruptTask]: UNKNOWN INTERRUPT" COLOR_RESET
                          "\r\n");
  }

  portYIELD_FROM_ISR(higher_priority_task_worken);
}