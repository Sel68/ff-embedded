#ifndef SPI_TASK_H
#define SPI_TASK_H

#include <cstdint>

#include "FreeRTOS.h"
#include "task.h"
#include "spi.h"

struct SpiRequest {
  uint8_t* tx;  // points into a DMA-safe buffer
  uint8_t* rx;  // NULL for transmit-only
  uint16_t len;
  TaskHandle_t caller;  // who to notify on completion
};

void SpiTransfer(uint8_t* tx, uint8_t* rx, uint16_t len);
void SpiInit(SPI_HandleTypeDef* hspi);

#endif  // SPI_TASK_H