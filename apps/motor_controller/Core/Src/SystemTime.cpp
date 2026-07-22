#include "SystemTime.h"

TIM_HandleTypeDef SystemTime::htim16;

void SystemTime::DelayUsInit() {
  // Timer clock = 48 MHz → prescaler 47 → 1 MHz → 1 tick = 1 µs
  __HAL_RCC_TIM16_CLK_ENABLE();
  htim16.Instance = TIM16;
  htim16.Init.Prescaler = 48 - 1;  // 48 MHz / 48 = 1 MHz
  htim16.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim16.Init.Period = 0xFFFF;  // free-running
  htim16.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  HAL_TIM_Base_Init(&htim16);
  HAL_TIM_Base_Start(&htim16);
}

void SystemTime::DelayUs(uint16_t us) {
  uint16_t start = __HAL_TIM_GET_COUNTER(&htim16);

  while ((uint16_t)(__HAL_TIM_GET_COUNTER(&htim16) - start) < us) {
  }
}