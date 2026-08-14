#include "SpiTask.h"

#include "FreeRTOS.h"
#include "TaskManager.h"
#include "semphr.h"
#include "spi.h"
#include "stream_buffer.h"

// Forward declaration of the radio SPI DMA completion callback defined in Sx1280Port.cpp
extern "C" void sx1280_spi_dma_done_callback(void);

#define SPI_TX_SIZE 32
#define STREAM_BUF_SIZE_SPI 128

static SPI_HandleTypeDef* _hspi;
static StreamBufferHandle_t txStream;
static SemaphoreHandle_t txDoneSem;  // singals DMA done

static QueueHandle_t spiQueue;

void SpiInit(SPI_HandleTypeDef* hspi) {
  _hspi = hspi;
  txStream = xStreamBufferCreate(STREAM_BUF_SIZE_SPI, 1);
  txDoneSem = xSemaphoreCreateBinary();
  spiQueue = xQueueCreate(8, sizeof(SpiRequest));
}

void TaskManager::SpiTask(void* argument) {
  for (;;) {
    SpiRequest req;
    xQueueReceive(spiQueue, &req, portMAX_DELAY);

    // robot.sensors.imu.ResetGPIO();  // CS low
    if (req.rx) {
      HAL_SPI_TransmitReceive_DMA(_hspi, req.tx, req.rx, req.len);
    } else {
      HAL_SPI_Transmit_DMA(_hspi, req.tx, req.len);
    }

    xSemaphoreTake(txDoneSem, portMAX_DELAY);  // ISR signals done
    // CS raised in the callback

    if (req.caller) xTaskNotifyGive(req.caller);  // wake the requester
  }
}

// Transmit + receive; blocks caller until rx is filled
void SpiTransfer(uint8_t* tx, uint8_t* rx, uint16_t len) {
  SpiRequest req = {nullptr, tx, rx, len, xTaskGetCurrentTaskHandle()};
  if (spiQueue) {
    xQueueSend(spiQueue, &req, portMAX_DELAY);
  } else {
    UART_PRINTF("no queue\r\n");
  }
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // wait until SpiTask finishes it
  // rx is now valid
}

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi) {
  if (hspi == &hspi4) {
    // IMU/Gyro DMA done → wake SpiTask
    BaseType_t hpw = pdFALSE;
    xSemaphoreGiveFromISR(txDoneSem, &hpw);
    portYIELD_FROM_ISR(hpw);
  } else if (hspi == &hspi1) {
    // when Radio DMA done, wake CommTask via Sx1280Port semaphore
    sx1280_spi_dma_done_callback();
  }
}

extern "C" void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi) {
  if (hspi == &hspi4) {
    BaseType_t hpw = pdFALSE;
    xSemaphoreGiveFromISR(txDoneSem, &hpw);
    portYIELD_FROM_ISR(hpw);
  }
}