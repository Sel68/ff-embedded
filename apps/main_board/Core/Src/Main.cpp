/*
  TODOs:
    IR board's DMA

*/

/*
  Main Board STM32H743ZIT6

  GPIO:

  A0  = UART4 TX @ DMA1 Stream7 (Drive Motor 3)
  A1  = UART4 RX @ DMA2 Stream4
  A2  = USART2 TX (FTDI OpenOCD)
  A3  = USART2 RX
  A5  = SPI1 SCLK (Radio)
  A6  = SPI1 MISO @ DMA1 Stream0
  A7  = SPI1 MOSI @ DMA2 Stream0
  A9  = USART1 TX @ DMA2 Stream6 (Drive Motor 1)
  A10 = USART1 RX @ DMA2 Stream5

  B2  = Radio PWR
  B5  = UART5 RX @ DMA1 Stream3 (Dribbler Motor 0)
  B6  = UART5 TX @ DMA1 Stream4
  B7  = IMU CS
  B10 = USART3 TX @ DMA1 Stream2 (Drive Motor 4)
  B11 = USART3 RX @ DMA1 Stream1
  B12 = Kicker CS
  B13 = SPI2 SCLK (Kicker)
  B14 = SPI2 MISO
  B15 = SPI2 MOSI

  C4  = Radio Busy
  C5  = Radio IRQ
  C13 = MAG LED

  E0  = UART8 RX (IR Board)
  E1  = UART8 TX
  E2  = SPI4 SCLK (IMU)
  E5  = SPI4 MISO @ DMA2 Stream2 (IMU)
  E6  = SPI4 MOSI @ DMA2 Stream3
  E14 = LED2
  E15 = LED1

  F0  = I2C SDA
  F1  = I2C SCL
  F3  = FEM CPS
  F4  = FEM CTX
  F5  = FEM CRX
  F6  = UART7 RX @ DMA1 Stream5 (Drive Motor 2)
  F7  = UART7 TX @ DMA1 Stream6
  F8  = Kick Dis2
  F9  = Kick Dis1
  F10 = Radio CS
  F12 = Radio RST

  G2  = Color Sensor LED1
  G3  = Color Sensor LED2
  G4  = Color Sensor LED3
  G5  = Color Sensor I2C SCL
  G6  = Color Sensor I2C SDA
  G9  = USART6 RX @ DMA2 Stream1 (Logging)
  G10 = Kick done
  G11 = Kick charge
  G13 = Power-board MCUs RST
  G14 = USART6 TX @ DMA2 Stream7
*/

#include "main.h"

#include <stdio.h>
#include <string.h>

#include "FlashBoards.h"
#include "FreeRTOS.h"
#include "Peripherals.h"
#include "TaskManager.h"
#include "Timing.h"
#include "cmsis_os2.h"
#include "dribbler_motor_controller_bin.h"
#include "i2c.h"
#include "motor_controller_bin.h"
#include "tca9539.h"

// TODO:
// static constexpr uint8_t device_id = 1;  // DEVICE_ID;
uint8_t device_id = 1;

bool power_board_flash_status = false;

#if (FLASH_POWER_BOARD == 0)
unsigned char motor_controller_bin[] = {};
unsigned int motor_controller_bin_len = 0;

unsigned char dribbler_motor_controller_bin[] = {};
unsigned int dribbler_motor_controller_bin_len = 0;

unsigned char ir_controller_bin[] = {};
unsigned int ir_controller_bin_len = 0;
#endif

void OsInit() {
  osKernelInitialize();
  TaskManager::CreateDatastructures();
  TaskManager::CreateTasks();
  HAL_SuspendTick();
  UART_PRINTF(COLOR_GREEN "[MainBoard::OsInit]: Tasks Created" COLOR_RESET
                          "\r\n");
  robot.Init();  // Initialize kicker GPIO + timers before any task uses them
  osKernelStart();

  while (1) {
    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
    // HAL_Delay(1000);
    UART_PRINTF(COLOR_RED "[MainBoard::OsInit] FAILED" COLOR_RESET "\r\n");
  }
}

int main(void) {
  // static_assert(device_id != 0 && "DEVICE ID OF ROBOT CANNOT BE ZERO\r\n");
  RegisterClock(GetUs);
  RegisterUartTransmitFunction(UartSend);
  PeripheralsInit();
  OsInit();
}

void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t* file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

int __io_putchar(int ch) {
  HAL_UART_Transmit(&husart2, (uint8_t*)&ch, 1, HAL_MAX_DELAY);
  return ch;
}