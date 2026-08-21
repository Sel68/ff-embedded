#include "SpiTask.h"

#include "FreeRTOS.h"
#include "TaskManager.h"
#include "semphr.h"
#include "spi.h"
#include "stream_buffer.h"

extern SemaphoreHandle_t spi1_tx_done_sem;
extern SemaphoreHandle_t spi4_tx_done_sem;

// Transmit + receive; blocks caller until rx is filled
void SpiTransfer(SPI_HandleTypeDef* hspi, uint8_t* tx, uint8_t* rx, uint16_t len) {
  TaskHandle_t caller = xTaskGetCurrentTaskHandle();
  ulTaskNotifyValueClear(caller, 0xFFFFFFFF);
  HAL_StatusTypeDef status;

  if (rx) {
    status = HAL_SPI_TransmitReceive_DMA(hspi, tx, rx, len);
  } else {
    status = HAL_SPI_Transmit_DMA(hspi, tx, len);
  }

  if (status != HAL_OK) {
    UART_PRINTF("[SpiTransfer]: ERROR!\r\n");
    return;
  }

  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi) {
  BaseType_t hpw = pdFALSE;
  if (hspi == &hspi4) {
    if (TaskManager::imu_task_handle) vTaskNotifyGiveFromISR(TaskManager::imu_task_handle, &hpw);
  } else if (hspi == &hspi1) {
    if (TaskManager::comm_task_handle) vTaskNotifyGiveFromISR(TaskManager::comm_task_handle, &hpw);
  }
  portYIELD_FROM_ISR(hpw);
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi) {
  BaseType_t hpw = pdFALSE;
  if (hspi == &hspi4) {
    if (TaskManager::imu_task_handle) vTaskNotifyGiveFromISR(TaskManager::imu_task_handle, &hpw);
  } else if (hspi == &hspi1) {
    if (TaskManager::comm_task_handle) vTaskNotifyGiveFromISR(TaskManager::comm_task_handle, &hpw);
  }
  portYIELD_FROM_ISR(hpw);
}