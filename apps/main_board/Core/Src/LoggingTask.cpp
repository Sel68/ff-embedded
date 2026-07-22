#include "UartDMA.h"

#include "FreeRTOS.h"
#include "TaskManager.h"
#include "semphr.h"
#include "stream_buffer.h"

#define STREAM_BUF_SIZE 512  // total byte capacity of stream buffer
#define TX_CHUNK_SIZE 128    // max bytes per DMA transfer

static StreamBufferHandle_t txStream;
SemaphoreHandle_t log_tx_done_sem;  // singals DMA done

void UART_TX_Init(UART_HandleTypeDef* huart) {
  txStream = xStreamBufferCreate(STREAM_BUF_SIZE, 1);
  log_tx_done_sem = xSemaphoreCreateBinary();
}

void TaskManager::LoggingTask(void* argument) {
  __attribute__((section(".dma_buffers"), aligned(128))) static uint8_t txBuf[TX_CHUNK_SIZE];

  for (;;) {
    // we block here, waiting until the data arrives.
    // xStreamBufferRecive by design doesn't use CPU while waiting
    // because scheduler only wakes this up when bytes are available
    if (!txStream) {
      txBuf[0] = 'N';
      HAL_UART_Transmit_DMA(&huart6, txBuf, 5);
    }
    size_t len = xStreamBufferReceive(txStream, txBuf, TX_CHUNK_SIZE,
                                      portMAX_DELAY  // wait forever
    );

    if (len > 0) {
      HAL_UART_Transmit_DMA(&huart6, txBuf, (uint16_t)len);

      // block until DMA completes the transfer and tell us using semaphore in its callback
      if (log_tx_done_sem) xSemaphoreTake(log_tx_done_sem, portMAX_DELAY);
    }
  }
}

// Send from Any task --- thread safe, non-blocking
void UART_TX_Send(const uint8_t* data, uint16_t len) {
  // portMAX_DELAY means block the task if the stream is full.
  // so that we don't drop silently
  if (txStream) xStreamBufferSend(txStream, data, len, portMAX_DELAY);
}

