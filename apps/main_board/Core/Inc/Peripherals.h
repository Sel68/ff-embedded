#ifndef PERIPHERALS_H
#define PERIPHERALS_H

#include "GPIO.h"
#include "Uart.h"
#include "UartDMA.h"
#include "i2c.h"
#include "main.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

void SystemClockInit();
void PeripheralClocksInit();
void GPIOInit();
void DMAInit();
void SPIInit();
void PeripheralsInit();
void MPU_Config();
void UartInit();

#endif  // PERIPHERALS_H