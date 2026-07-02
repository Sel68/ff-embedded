#include <string>

#include "BaseStationComm.h"
#include "FreeRTOS.h"
#include "NetworkConfig.h"
#include "RobotComm.h"
#include "Sx1280.h"
#include "SystemConstants.h"
#include "TaskManager.h"

// TODO: Remove when robot code is moved to main board
uint8_t device_id = 0;

SemaphoreHandle_t sx1280_busy_sem;

void UDPInit() { socket(0, Sn_MR_UDP, NetworkConfig::base_station_port, 0); }

int counter = 0;
int gap = 0;
int num = 10000;

void RunDummyScheduler() {
  int wait = 100;
  static uint32_t t_last = GetUs();
  uint32_t t_now = GetUs();
  gap += ((t_now - t_last) - wait);
  t_last = t_now;
  WaitUs(wait);

  ++counter;
  if (counter == num) {
    UART_PRINTF("[RunDummyScheduler]: Cycle t_us = %d, gap = %d, t_ms %d\r\n", t_now, gap / num,
      GetCurrentTimeMs());
      counter = 0;
      gap = 0;
  }

  // osDelay(1000);
}

void TaskManager::CommTask(void* argument) {
  if (device_id == 0) {
    UDPInit();
  }

  sx1280_busy_sem = xSemaphoreCreateBinary();

  osDelay(pdMS_TO_TICKS(10));
  sx1280_first_contact();
  if (sx1280_config_gfsk() != 0) {
    UART_PRINTF(COLOR_RED "[TaskManager::CommTask]: Failed GFSK config");
  }
  osDelay(pdMS_TO_TICKS(10));

  while (1) {
    /******************** BASE STATION COMMS *************/
    // HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);

    RunBaseStationScheduler();
    // RunDummyScheduler();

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
    vTaskNotifyGiveFromISR(TaskManager::comm_interrupt_task_handle, &higherPriorityTaskWoken);
  } else if (GPIO_Pin == RADIO_BUSY_Pin) {
    BaseType_t woken = pdFALSE;
    if (sx1280_busy_sem) {
      xSemaphoreGiveFromISR(sx1280_busy_sem, &woken);
    } else
      UART_PRINTF("noooooo bsy\r\n");
  }

  portYIELD_FROM_ISR(higherPriorityTaskWoken);
}