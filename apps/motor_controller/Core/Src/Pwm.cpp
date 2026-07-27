#include "Uart.h"
#include "stm32f031x6.h"
#include "Motor.h"

void PWMInit(void) {
  // 1. Enable all the necessary clocks
  RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_SYSCFGCOMPEN;
  RCC->AHBENR |= RCC_AHBENR_GPIOAEN | RCC_AHBENR_GPIOBEN | RCC_AHBENR_GPIOFEN | RCC_AHBENR_DMA1EN;

  // 2. Configure GPIO Pins
  // 2a. Output pins
  GPIO_InitTypeDef GPIO_InitStruct{};
  GPIO_InitStruct.Pin = STBY_2_Pin | STBY_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = OC_SEL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(OC_SEL_GPIO_Port, &GPIO_InitStruct);

  // 2b. Set output pin states before any AF pins go live
  HAL_GPIO_WritePin(OC_SEL_GPIO_Port, OC_SEL_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOF, STBY_2_Pin | STBY_1_Pin, GPIO_PIN_SET);

  // 2c. Input pins
  GPIO_InitStruct.Pin = TIM1_CH1N_Pin | TIM1_CH2N_Pin | TIM1_CH3N_Pin | TIM1_BKIN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM1;
  HAL_GPIO_Init(TIM1_CHxN_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = TIM1_CH1_Pin | TIM1_CH2_Pin | TIM1_CH3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;  // TODO: DOWN?
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM1;
  HAL_GPIO_Init(TIM1_CHx_Port, &GPIO_InitStruct);

  // 4. Configure the timer
  TIM1->PSC = 0;
  TIM1->ARR = 1004;
  TIM1->RCR = 0;
  TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CMS_0 | TIM_CR1_CKD_0;

  // 5. Enable preload for CC1E, CC1NE, OC1M (TODO: Understand this)
  // Preload configuration bits to update with COM event
  TIM1->CR2 = TIM_CR2_CCPC;

  // 6. Over current protection (HARD SHUTDOWN)
  // Working: OCP goes to BKIN. No OCREF-clear, no ETF trigger. Leave SMCR at reset so counter
  // free-runs. Ours is different from TIGERs
  //  0000
  //  1111 = [Max noise filtering on the selected trigger]
  //  0111 = [Trigger Source=External Trigger Input]
  //  1    = [Enable OCREF Clear Selection. If external trigger high -> PWM channels low]
  //   110 = [Trigger mode, means CNT is frozen until triggered]
  // TIM1->SMCR = TIM_SMCR_OCCS | TIM_SMCR_ETF | TIM_SMCR_TS | TIM_SMCR_SMS_2 | TIM_SMCR_SMS_1;
  TIM1->SMCR = 0;

  // 6b. Disable interrupts and status
  TIM1->DIER = 0;
  TIM1->SR = 0;

  // 7. Phase commutation (TODO: Do this)
  TIM1->CCMR1 = CCMR1_PHASE1_OFF | CCMR1_PHASE2_OFF;   // CH2 | CH1
  TIM1->CCMR2 = CCMR2_PHASE3_OFF | CCMR2_PHASE4_PWM2;  // CH4 | CH3 // TODO: PWM2 or 1???
  TIM1->CCER = CCER_PHASE1_OFF | CCER_PHASE2_OFF | CCER_PHASE3_OFF | CCER_PHASE4_PWM2;
  // Load initial benchmark values into comparison registers
  TIM1->CCR1 = 1004;
  TIM1->CCR2 = 1004;
  TIM1->CCR3 = 1004;
  TIM1->CCR4 = 20;  // 400ns ADC conversion trigger isolation window

  // 8. Configure break and dead-time register
  // OSSR/OSS: outputs forced to inactive level when MOE = 0
  // DTG = 6: 250ns dead-time
  // BKE = break enabled, bkp = active high break input
  // AOE deliberately not step. MOE stays 0 after break until firmware clears it
  TIM1->BDTR =
      TIM_BDTR_OSSR | TIM_BDTR_OSSI | (6u << TIM_BDTR_DTG_Pos) | TIM_BDTR_BKE | TIM_BDTR_BKP;

  // TODO: Not needed for now. Do later
  // 9. Configure TIM1 Master DMA
  // Target= CCR1, 3 Sequential transfer => writes to CCR1, CCR2, CCR3 using single DMA access
  // DBL = DMA Burst Length, DBA = DMA Base Address
  // 0000 0010 0000 1101
  TIM1->DCR = (2u << TIM_DCR_DBL_Pos) | (13u << TIM_DCR_DBA_Pos);

  // 10. Hardware hardfault & memory protection lock (TODO: Understand)
  SYSCFG->CFGR2 |= SYSCFG_CFGR2_SRAM_PARITY_LOCK | SYSCFG_CFGR2_LOCKUP_LOCK;

  // TODO: Not needed for now. Do later
  // 11. DMA Channel 5 Configuration: TIM1 Update Event (TIM1_UP) Burst
  // DMA1_Channel5->CCR = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0 |
  //                      DMA_CCR_CIRC | DMA_CCR_PL_0;  // Channel Configuration Register
  // DMA1_Channel5->CMAR = (uint32_t)motor.ccr_shadow;  // src
  // DMA1_Channel5->CPAR = (uint32_t)&TIM1->DMAR;       // dest
  // DMA1_Channel5->CNDTR = 3;                          // Num data points to move from src -> dest
  // DMA1->IFCR = DMA_IFCR_CGIF5;                       // Clear this channel's global interrupt
  // flag DMA1_Channel5->CCR |= DMA_CCR_EN;

  // 12. DMA Channel 4 Configuration: Encoder Position Capture (TIM1_CH4 Event)
  DMA1_Channel4->CCR =
      DMA_CCR_MINC | DMA_CCR_PL | DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_0 | DMA_CCR_CIRC;
  DMA1_Channel4->CPAR = (uint32_t)&TIM3->CNT;              // src
  DMA1_Channel4->CMAR = (uint32_t)motor.encoder_dma_data;  // dest
  DMA1_Channel4->CNDTR = 8;
  DMA1->IFCR = DMA_IFCR_CGIF4;
  DMA1_Channel4->CCR |= DMA_CCR_EN;

  // 13. NVIC
  NVIC_SetPriority(TIM1_BRK_UP_TRG_COM_IRQn, 0);  // Note: F0 has no subpriority
  NVIC_EnableIRQ(TIM1_BRK_UP_TRG_COM_IRQn);

  // 14. Start
  // This loads the first DMA set (DMA1_Channel5) and latches the initial CCMR / CCER phase
  // mappings
  TIM1->EGR = TIM_EGR_UG | TIM_EGR_COMG;

  // 14a. Startup failure
  if (TIM1->SR & TIM_SR_BIF) {
    TIM1->SR = ~TIM_SR_BIF;
    UART_PRINTF("[MX_TIM1_Init]: Failed\r\n");
    return;
    // don't enable MOE
  }

  TIM1->SR = 0;

  TIM1->BDTR |= TIM_BDTR_MOE;  // Main Output Enable
  TIM1->CR1 |= TIM_CR1_CEN;    // Start timer

  // 15. Interrupts (Update Interrupt, DMA interrupts)
  TIM1->DIER |=
      TIM_DIER_UIE | TIM_DIER_BIE | TIM_DIER_CC4DE;  // TODO: Add TIM_DIER_UDE when we use DMA1_CH5

  // 15. Repetition counter
  TIM1->RCR = 1;
  TIM1->EGR = TIM_EGR_UG;  // Reload with new RCR
}
