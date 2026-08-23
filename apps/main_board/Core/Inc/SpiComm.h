#ifndef SPI_COMM_H
#define SPI_COMM_H

#include <cstdint>

#include "FreeRTOS.h"
#include "spi.h"
#include "task.h"

void SpiTransfer(SPI_HandleTypeDef* hspi, uint8_t* tx, uint8_t* rx, uint16_t len);

#endif  // SPI_COMM_H