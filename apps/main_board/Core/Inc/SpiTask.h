#ifndef SPI_TASK_H
#define SPI_TASK_H

#include <cstdint>

#include "FreeRTOS.h"
#include "spi.h"
#include "task.h"

struct SpiRequest {
  SPI_HandleTypeDef* hspi;
  uint8_t* tx;  // points into a DMA-safe buffer
  uint8_t* rx;  // NULL for transmit-only
  uint16_t len;
  TaskHandle_t caller;  // who to notify on completion
};

void SpiTransfer(SPI_HandleTypeDef* hspi, uint8_t* tx, uint8_t* rx, uint16_t len);

#endif  // SPI_TASK_H