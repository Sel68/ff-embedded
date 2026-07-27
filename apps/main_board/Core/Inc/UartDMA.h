#pragma once

#include "FreeRTOS.h"
#include "main.h"

void UART_TX_Send(const uint8_t* data, uint16_t len);  // call from any task