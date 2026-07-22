#include "SpiTask.h"

#include "FreeRTOS.h"
#include "TaskManager.h"
#include "semphr.h"
#include "spi.h"
#include "stream_buffer.h"

static QueueHandle_t spiQueue;

void TaskManager::SpiTask(void* argument) {
  spiQueue = xQueueCreate(8, sizeof(SpiRequest));

  for (;;) {
    SpiRequest req;
    xQueueReceive(spiQueue, &req, portMAX_DELAY);

    if (req.rx) {
      HAL_SPI_TransmitReceive_DMA(req.hspi, req.tx, req.rx, req.len);
    } else {
      HAL_SPI_Transmit_DMA(req.hspi, req.tx, req.len);
    }
  }
}

// Transmit + receive; blocks caller until rx is filled
void SpiTransfer(uint8_t* tx, uint8_t* rx, uint16_t len) {
  if (!spiQueue) {
    UART_PRINTF(COLOR_RED "[SpiTransfer]: NO QUEUE\r\n");
  }

  SpiRequest req = {nullptr, tx, rx, len, xTaskGetCurrentTaskHandle()};

  if (req.caller == TaskManager::imu_task_handle) {
    req.hspi = &hspi4;
  } else if (req.caller == TaskManager::comm_task_handle) {
    req.hspi = &hspi1;
  }

  xQueueSend(spiQueue, &req, portMAX_DELAY);

  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // Wait until spi is done
}