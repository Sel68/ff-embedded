/*
 Configure pins as
 * Analog
 * Input
 * Output
 * EVENT_OUT
 * EXTI
 */

#include "gpio.h"

void LedInit(void) {
  // 1. Enable clock
  RCC->AHBENR |= RCC_AHBENR_GPIOBEN;

  // 2. Configure gpio pins
  GPIO_InitTypeDef GPIO_InitStruct{};
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  // 3. Use the pin
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
}