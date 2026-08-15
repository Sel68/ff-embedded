#include "SystemTime.h"

void SystemTime::Init() {
  // 0. Clock
  RCC->APB2ENR |= RCC_APB2ENR_TIM16EN;

  // 1. Pins. NONE

  // 2. Timer base
  TIM16->PSC = 47;  // 1 MHz = 1us
  TIM16->ARR = UINT16_MAX;
  TIM16->RCR = 0;
  TIM16->EGR = TIM_EGR_UG;
  TIM16->SR = 0;

  // 3. Start
  TIM16->CR1 |= TIM_CR1_CEN;
}

void SystemTime::DelayUs(uint16_t us) {
  uint16_t start = TIM16->CNT;

  while ((uint16_t)(TIM16->CNT - start) < us) {
  }

  // 1007
}