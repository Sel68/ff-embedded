#include <string>

#include "FreeRTOS.h"
#include "NetworkConfig.h"
#include "RobotComm.h"
#include "Sx1280.h"
#include "SystemConstants.h"
#include "TaskManager.h"
#include "semphr.h"

uint8_t device_id = DEVICE_ID;

// static_assert(device_id != 0 && "DEVICE ID OF ROBOT CANNOT BE ZERO\r\n");

int sent = 0;
SemaphoreHandle_t sx1280_busy_sem;

void TaskManager::CommTask(void* argument) {
  UART_PRINTF("[TaskManager::CommTask]: Started\r\n");
  sx1280_busy_sem = xSemaphoreCreateBinary();

  osDelay(pdMS_TO_TICKS(100));
  // WaitUs(100 * 1000);
  sx1280_first_contact();
  if (sx1280_config_gfsk() != 0) {
    UART_PRINTF(COLOR_RED "[TaskManager::CommTask]: Failed GFSK config" COLOR_RESET "\r\n");
  }
  osDelay(pdMS_TO_TICKS(100));
  // WaitUs(100 * 1000);

  while (1) {
    sent++;
    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
    UART_PRINTF(COLOR_BLUE "[TaskManager::CommTask]: Sent %d messages. t = %d" COLOR_RESET "\r\n",
                sent, GetCurrentTimeUs());
    // WaitUs(1000 * 1000);
    RunRobotScheduler();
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
    sx1280_port_def.sx1280_fem_off();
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

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  BaseType_t higherPriorityTaskWoken = pdFALSE;

  if (GPIO_Pin == RADIO_IRQ_Pin) {
    // GPIO_PinState s = HAL_GPIO_ReadPin(RADIO_IRQ_GPIO_Port, RADIO_IRQ_Pin);
    // UART_PRINTF("interrupt: %d\r\n", (int)s);
    vTaskNotifyGiveFromISR(TaskManager::comm_interrupt_task_handle, &higherPriorityTaskWoken);
  } else if (GPIO_Pin == RADIO_BUSY_Pin) {
    // GPIO_PinState s = HAL_GPIO_ReadPin(RADIO_BUSY_GPIO_Port, RADIO_BUSY_Pin);
    // UART_PRINTF("interrupt (busy): %d\r\n", (int)s);
    if (sx1280_busy_sem) {
      xSemaphoreGiveFromISR(sx1280_busy_sem, &higherPriorityTaskWoken);
    } else
      UART_PRINTF("noooooo bsy\r\n");
    // s = HAL_GPIO_ReadPin(RADIO_BUSY_GPIO_Port, RADIO_BUSY_Pin);
    // UART_PRINTF("interrupt (busy) leaving: %d\r\n", (int)s);
  } else {
    UART_PRINTF(COLOR_RED "[TaskManager::CommInterruptTask]: UNKNOWN INTERRUPT" COLOR_RESET
                          "\r\n");
  }

  portYIELD_FROM_ISR(higherPriorityTaskWoken);
}