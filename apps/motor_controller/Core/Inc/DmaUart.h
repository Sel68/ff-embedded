#pragma once

#include "main.h"
#include "stdint.h"
#include "stdbool.h"
#include "string.h"

#define TX_QUEUE_SIZE 8 // max pending transfers
#define TX_BUF_SIZE 128 // max bytes per transfer

typedef struct {
    uint8_t data[TX_BUF_SIZE];
    uint16_t len;
} TxJob;

void DMA_UART_Init(UART_HandleTypeDef* huart);
bool DMA_UART_Send(const uint8_t* data, uint16_t len);
void DMA_UART_TxCpltCallback(UART_HandleTypeDef* huart);