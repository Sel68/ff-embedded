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

#define TX_CHUNK_SIZE 128  // max bytes per DMA transfer

extern StreamBufferHandle_t log_tx_stream;
extern SemaphoreHandle_t log_tx_done_sem;

uint8_t emergency_log[] = "STREAM FULL\r\n";
uint8_t dma_fail_log[] = "LOG DMA FAIL\r\n";

void TaskManager::LoggingTask(void* argument) {
  __attribute__((section(".dma_buffers"), aligned(128))) static uint8_t txBuf[TX_CHUNK_SIZE];

  for (;;) {
    // we block here, waiting until the data arrives.
    // xStreamBufferRecive by design doesn't use CPU while waiting
    // because scheduler only wakes this up when bytes are available
    size_t len = xStreamBufferReceive(log_tx_stream, txBuf, TX_CHUNK_SIZE,
                                      portMAX_DELAY  // wait forever
    );

    if (len > 0) {
      HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&husart6, txBuf, (uint16_t)len);

      if (status != HAL_OK) {
        HAL_UART_Transmit(&husart6, dma_fail_log, sizeof(dma_fail_log) - 1, HAL_MAX_DELAY);
        continue;
      }

      // block until DMA completes the transfer and tell us using semaphore in its callback
      if (log_tx_done_sem) xSemaphoreTake(log_tx_done_sem, portMAX_DELAY);
    }
  }
}

void UartSend(const uint8_t* data, uint16_t len) {
  if (log_tx_stream) {
    size_t sent_bytes = xStreamBufferSend(log_tx_stream, data, len, 0);
    if (sent_bytes != len) {
      HAL_UART_Transmit(&husart6, emergency_log, sizeof(emergency_log) - 1, HAL_MAX_DELAY);
      // while (1) {
      // }
    }
  } else
    HAL_UART_Transmit(&husart6, data, len, HAL_MAX_DELAY);
}

/*
  1. UART_PRINTF(data, len);        (format)
  2. Formatting                     (msg) TODO: multi-msgs
  3. UartSend(data, len);       (log_tx_stream)
  4. Store data in stream
  5. Get out

  Logging Task:
  1. Wait for data in stream
  2. Receive data from stream       (txBuf)
  3. Send data to dma


*/