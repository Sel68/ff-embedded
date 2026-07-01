#pragma once

#include "FreeRTOS.h"
#include "main.h"


void UART_TX_Init(UART_HandleTypeDef *huart); 
// In taskManager.h
// void UART_TX_Task(void *argument);          // register this as a FreeRTOS task
void UART_TX_Send(const uint8_t *data, uint16_t len);  // call from any task
