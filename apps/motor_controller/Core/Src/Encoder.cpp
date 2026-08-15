#include "Motor.h"
#include "stm32f031x6.h"

void EncoderInit(void) {
  // 0. Clocks
  RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
  RCC->AHBENR |= RCC_AHBENR_GPIOAEN;

  __DSB();

  // 1. Encoder A/B pins as AF1 (TIM3_CH1 and CH2), no pull
  GPIO_InitTypeDef GPIO_InitStruct{};
  GPIO_InitStruct.Pin = Encoder_A_Pin | Encoder_B_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM3;
  HAL_GPIO_Init(Encoder_Port, &GPIO_InitStruct);

  // Calculations
  uint16_t ppr = 360;
  uint16_t arr = 4 * 4 * 360; // 4 * ppr;

  // 2. Time base
  TIM3->CR1 = TIM_CR1_ARPE;
  TIM3->CR2 = 0;
  TIM3->PSC = 0;     // Divides encoder pulses, which we don't want, so 0
  TIM3->ARR = arr - 1;  // 4 * PPR = 4 * 360 = 1440
  TIM3->DIER = 0;
  TIM3->EGR = TIM_EGR_UG;  // Simulate an update event. Preloads are loaded
  TIM3->SR = 0;

  // 3. Slave mode (encoder mode 3, count both edge on TI1, TI2)
  // trigger = ITR1 (TIM2's TRGO) for the CC3 capture below
  TIM3->SMCR = TIM_SMCR_TS_0 | (3U << TIM_SMCR_SMS_Pos);

  // 4. IC1 <- TI1, IC2 <- TI2, filter 2 (4 samples at 48 MHz), no PSC
  TIM3->CCMR1 = TIM_CCMR1_CC1S_0 | (2U << TIM_CCMR1_IC1F_Pos) | TIM_CCMR1_CC2S_0 |
                (2U << TIM_CCMR1_IC2F_Pos);

  // 5. IC3 <- TRC (TIM2's TRGO) => latch encoder position on each Hall edge
  TIM3->CCMR2 = TIM_CCMR2_CC3S;

  // 6. Enable all three captures
  TIM3->CCER = TIM_CCER_CC3E; // for CC1 and 2?

  // 7. Start
  TIM3->CR1 |= TIM_CR1_CEN;
}