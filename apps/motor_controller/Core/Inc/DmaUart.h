#pragma once

#include "main.h"
#include "stdbool.h"
#include "stdint.h"
#include "string.h"

#define TX_QUEUE_SIZE 3  // max pending transfers
#define TX_BUF_SIZE 62   // max bytes per transfer

typedef struct {
  uint8_t data[TX_BUF_SIZE];
  uint16_t len;
} TxJob;

void DMA_UART_Send(const uint8_t* data, uint16_t len);
void TxStartNext();