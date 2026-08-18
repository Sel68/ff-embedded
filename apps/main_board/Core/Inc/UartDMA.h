#pragma once

#include "FreeRTOS.h"
#include "main.h"

void UartSend(const uint8_t* data, uint16_t len);  // call from any task