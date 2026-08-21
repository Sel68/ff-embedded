#include <string>

#include "FreeRTOS.h"
#include "NetworkConfig.h"
#include "Sx1280.h"
#include "SystemConstants.h"
#include "TaskManager.h"
#include "Timing.h"
#include "Uart.h"

uint32_t t_irq = 0;  // Exact time when RADIO_IRQ comes

void TaskManager::CommTask(void* argument) {
  if (motor_send_task_handle) {
    // Wait until ColorSensorTask is finished
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  }

  robot.radio.Init();

  while (1) {
    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
    robot.radio.RunRobotScheduler();
  }
}

void TaskManager::CommInterruptTask(void* argument) {
  uint16_t irq = 0;

  while (!comm_task_handle) {
    UART_PRINTF(COLOR_RED "[TaskManager::CommInterruptTask]: Please run comm task" COLOR_RESET
                          "\r\n");
    osDelay(1000);
  }

  while (1) {
    // 0. Sleep until TX, RX, or Timeout occurs. Through Radio IRQ Pin
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    // 1. Get interrupt status from the chip
    irq = sx1280_get_irq();
    sx1280_clear_irq(0xFFFF);
    // do NOT call sx1280_fem_off() here.
    // CommInterruptTask does not know whether a TX or RX was in flight.
    // Turning the FEM off unconditionally here races with SendRadioMsg/ ReceiveRadioMsg

    // Already in RX?
    sx1280_get_mode();

    // 1. TIMEOUT
    if (irq & SX1280_IRQ_RX_TX_TIMEOUT) {
      UART_PRINTF(COLOR_RED "[TaskManager::CommInterruptTask]: TIMEOUT. t: %u" COLOR_RESET "\r\n",
                  t_irq);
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

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  BaseType_t higher_priority_task_worken = pdFALSE;
  if (GPIO_Pin == RADIO_IRQ_Pin) {  // TX, RX, TIMEOUT
    t_irq = GetCurrentCalibratedTimeUs();
    if (TaskManager::comm_interrupt_task_handle)
      vTaskNotifyGiveFromISR(TaskManager::comm_interrupt_task_handle,
                             &higher_priority_task_worken);
  } else if (GPIO_Pin == RADIO_BUSY_Pin) {  // BUSY
    if (robot.radio.chip_busy_sem)
      xSemaphoreGiveFromISR(robot.radio.chip_busy_sem, &higher_priority_task_worken);
  } else {
    UART_PRINTF(COLOR_RED "[TaskManager::CommInterruptTask]: UNKNOWN INTERRUPT" COLOR_RESET
                          "\r\n");
  }
  portYIELD_FROM_ISR(higher_priority_task_worken);
}