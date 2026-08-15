#include "stm32f031x6.h"
#include "tim.h"

void HallInit(void) {
  // 0. Enable clocks
  RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;  // Tim2
  RCC->AHBENR |= RCC_AHBENR_GPIOAEN;   // GPIOA

  // 1. Congifure GPIO pins
  GPIO_InitTypeDef GPIO_InitStruct{};
  GPIO_InitStruct.Pin = HallA_Pin | HallB_Pin | HallC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;            // Schmitt trigger does push-pull
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;  // Unused for input pins
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // 2. Initialize timer
  TIM2->PSC = 0;  // 48 MHz = 20.833ns per tick
  TIM2->ARR = UINT32_MAX;
  TIM2->CR1 = 0;  // CMS = 0, CKD = 0, ARPE = 0

  // 3. XOR TI1,TI2,TI3 into TI1. TRGO = Reset (MMS = 0)
  TIM2->CR2 = TIM_CR2_TI1S;

  // 4. TI1F edge detector as TRGI, slave mode reset
  TIM2->SMCR = TIM_SMCR_TS_2 | TIM_SMCR_SMS_2;

  TIM2->SR = 0;
  TIM2->DIER = 0;  // polled via CC1IF, no interrupt

  // 5. IC1 mapped to TRC (the XOR output) = BOTH edges via TI1F_ED, so CCR1 holds a 60-degree
  // interval.
  // UNUSED(filter = 7). Using filter = 15 because we have too much noise (was reduced by
  // moving the PWM / Hall wires away from each other but noise still exists). Problem is that
  // GPIOA pin itself has no filtering, so noise there. CCMR1 = [Channel 2, Channel 1] = [, ]
  TIM2->CCMR1 = TIM_CCMR1_CC1S | (15U << TIM_CCMR1_IC1F_Pos);
  TIM2->CCMR2 = 0;  // Nothing on channel 3 and 4

  // 6. Capture enabled
  TIM2->CCER = TIM_CCER_CC1E;

  // 7. Clear stale flags, then start
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0;
  TIM2->CR1 |= TIM_CR1_CEN;
}