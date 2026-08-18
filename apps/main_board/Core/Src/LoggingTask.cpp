#include "FreeRTOS.h"
#include "TaskManager.h"
#include "UartDMA.h"
#include "semphr.h"
#include "stream_buffer.h"

/*
  TODO:
    * Use memory protected buffer of chunks instead of stream buffer
    * Chunks in buffer won't be copied to DMA
    *
*/

#define STREAM_BUF_SIZE 512  // total byte capacity of stream buffer
#define TX_CHUNK_SIZE 128    // max bytes per DMA transfer

static StreamBufferHandle_t txStream;
SemaphoreHandle_t log_tx_done_sem;  // singals DMA done

void TaskManager::LoggingTask(void* argument) {
  __attribute__((section(".dma_buffers"), aligned(128))) static uint8_t txBuf[TX_CHUNK_SIZE];
  txStream = xStreamBufferCreate(STREAM_BUF_SIZE, 1);
  log_tx_done_sem = xSemaphoreCreateBinary();

  for (;;) {
    // we block here, waiting until the data arrives.
    // xStreamBufferRecive by design doesn't use CPU while waiting
    // because scheduler only wakes this up when bytes are available
    size_t len = xStreamBufferReceive(txStream, txBuf, TX_CHUNK_SIZE,
                                      portMAX_DELAY  // wait forever
    );

    if (len > 0) {
      HAL_UART_Transmit_DMA(&husart6, txBuf, (uint16_t)len);

      // block until DMA completes the transfer and tell us using semaphore in its callback
      if (log_tx_done_sem) xSemaphoreTake(log_tx_done_sem, portMAX_DELAY);
    }
  }
}

// Send from Any task --- thread safe, non-blocking
void UartSend(const uint8_t* data, uint16_t len) {
  // portMAX_DELAY means block the task if the stream is full.
  // so that we don't drop silently
  if (txStream)
    xStreamBufferSend(txStream, data, len, portMAX_DELAY);
  else
    HAL_UART_Transmit(&husart6, data, len, HAL_MAX_DELAY);
}

/*
  1. UART_PRINTF(data, len);        (format)
  2. Formatting                     (msg) TODO: multi-msgs
  3. UartSend(data, len);       (txStream)
  4. Store data in stream
  5. Get out

  Logging Task:
  1. Wait for data in stream
  2. Receive data from stream       (txBuf)
  3. Send data to dma


*/