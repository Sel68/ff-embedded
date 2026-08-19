#include "SpiTask.h"

#include "FreeRTOS.h"
#include "TaskManager.h"
#include "semphr.h"
#include "spi.h"
#include "stream_buffer.h"

extern SemaphoreHandle_t spi_tx_done_sem;
extern QueueHandle_t spi_queue;

void TaskManager::SpiTask(void* argument) {
  for (;;) {
    SpiRequest req;
    xQueueReceive(spi_queue, &req, portMAX_DELAY);

    if (req.rx) {
      HAL_SPI_TransmitReceive_DMA(req.hspi, req.tx, req.rx, req.len);
    } else {
      HAL_SPI_Transmit_DMA(req.hspi, req.tx, req.len);
    }

    // Sleep until DMA finishes
    xSemaphoreTake(spi_tx_done_sem, portMAX_DELAY);

    // Wake up SPITransfer
    if (req.caller) xTaskNotifyGive(req.caller);
  }
}

// Transmit + receive; blocks caller until rx is filled
void SpiTransfer(SPI_HandleTypeDef* hspi, uint8_t* tx, uint8_t* rx, uint16_t len) {
  SpiRequest req = {hspi, tx, rx, len, xTaskGetCurrentTaskHandle()};
  if (spi_queue) {
    xQueueSend(spi_queue, &req, portMAX_DELAY);
  } else {
    UART_PRINTF("no queue\r\n");
  }
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // wait until SpiTask finishes it
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi) {
  BaseType_t hpw = pdFALSE;
  if (spi_tx_done_sem) xSemaphoreGiveFromISR(spi_tx_done_sem, &hpw);
  portYIELD_FROM_ISR(hpw);
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi) {
  BaseType_t hpw = pdFALSE;
  if (spi_tx_done_sem) xSemaphoreGiveFromISR(spi_tx_done_sem, &hpw);
  portYIELD_FROM_ISR(hpw);
}