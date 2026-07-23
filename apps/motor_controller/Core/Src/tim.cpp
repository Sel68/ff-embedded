#include "MotorFlags.h"
#include "tim.h"
#include "Motor.h"

TIM_HandleTypeDef htim1;
DMA_HandleTypeDef hdma_tim1_up;
DMA_HandleTypeDef hdma_tim1_ch4;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim14;

void MX_TIM1_Init(void) {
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

  // 9. Configure TIM1 Master DMA
  // Target= CCR1, 3 Sequential transfer => writes to CCR1, CCR2, CCR3 using single DMA access
  // DBL = DMA Burst Length, DBA = DMA Base Address
  // 0000 0010 0000 1101
  TIM1->DCR = (2u << TIM_DCR_DBL_Pos) | (13u << TIM_DCR_DBA_Pos);

  // 10. Hardware hardfault & memory protection lock (TODO: Understand)
  SYSCFG->CFGR2 |= SYSCFG_CFGR2_SRAM_PARITY_LOCK | SYSCFG_CFGR2_LOCKUP_LOCK;

  // 11. DMA Channel 5 Configuration: TIM1 Update Event (TIM1_UP) Burst
  DMA1_Channel5->CCR = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0 |
                       DMA_CCR_CIRC | DMA_CCR_PL_0;    // Channel Configuration Register
  // DMA1_Channel5->CMAR = (uint32_t)driveMotor.dmaData;  // src
  DMA1_Channel5->CPAR = (uint32_t)&TIM1->DMAR;         // dest
  DMA1_Channel5->CNDTR = 24;                           // Num data points to move from src -> dest
  DMA1->IFCR = DMA_IFCR_CGIF5;  // Clear this channel's global interrupt flag
  DMA1_Channel5->CCR |= DMA_CCR_EN;
  // TODO: where are we linking this dma to the timer descriptor?

  // 12. DMA Channel 4 Configuration: Encoder Position Capture (TIM1_CH4 Event)
  DMA1_Channel4->CCR =
      DMA_CCR_MINC | DMA_CCR_PL | DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_0 | DMA_CCR_CIRC;
  DMA1_Channel4->CPAR = (uint32_t)&TIM3->CNT;               // src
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
  TIM1->SR = 0;

  // 14a. Startup failure
  if (TIM1->SR & TIM_SR_BIF) {
    TIM1->SR = ~TIM_SR_BIF;
    UART_PRINTF("[MX_TIM1_Init]: Failed\r\n");
    return;
    // don't enable MOE
  }

  TIM1->BDTR |= TIM_BDTR_MOE;  // Main Output Enable
  TIM1->CR1 |= TIM_CR1_CEN;    // Start timer

  // 15. Interrupts (Update Interrupt, DMA interrupts)
  TIM1->DIER |= TIM_DIER_UIE | TIM_DIER_BIE | TIM_DIER_UDE | TIM_DIER_CC4DE;

  // 15. Repetition counter
  TIM1->RCR = 1;
  TIM1->EGR = TIM_EGR_UG;  // Reload with new RCR
}

void MX_TIM2_Init(void) {
  // 0. Enable clocks
  RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;  // Tim2
  RCC->APB2ENR |= RCC_AHBENR_GPIOAEN;  // GPIOA

  // 1. Congifure GPIO pins
  /**TIM2 GPIO Configuration
  PA0     ------> TIM2_CH1
  PA1     ------> TIM2_CH2
  PA2     ------> TIM2_CH3
  */
  GPIO_InitTypeDef GPIO_InitStruct{};
  GPIO_InitStruct.Pin = HallA_Pin | HallB_Pin | HallC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;  // Unused for input pins
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // 2. Initialize timer
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 0xFFFFFFFF;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
    Error_Handler();
  }

  // 3. Configure it in hall sensor mode
  TIM_HallSensor_InitTypeDef hall{};
  hall.IC1Polarity = TIM_ICPOLARITY_BOTHEDGE;
  hall.IC1Prescaler = TIM_ICPSC_DIV1;
  hall.IC1Filter = 7;
  hall.Commutation_Delay = 0;
  HAL_TIMEx_HallSensor_Init(&htim2, &hall);

  // 5. Configure slave mode (TODO: Understand)
  TIM_SlaveConfigTypeDef slave_config{};
  slave_config.SlaveMode = TIM_SLAVEMODE_RESET;  // Reset counter on trigger
  slave_config.InputTrigger =
      TIM_TS_TI1F_ED;  // TI1 Filtered Edge Detector (matches TS_2 / TS=100)
  slave_config.TriggerPolarity = TIM_TRIGGERPOLARITY_RISING;
  slave_config.TriggerPrescaler = TIM_TRIGGERPRESCALER_DIV1;
  slave_config.TriggerFilter = 0x07;
  HAL_TIM_SlaveConfigSynchro(&htim2, &slave_config);

  // 6. Start
  HAL_TIMEx_HallSensor_Start(&htim2);
}

void MX_TIM3_Init(void) {
  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig{};
  TIM_MasterConfigTypeDef sMasterConfig{};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK) {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
}
/* TIM14 init function */
void MX_TIM14_Init(void) {
  /* USER CODE BEGIN TIM14_Init 0 */

  /* USER CODE END TIM14_Init 0 */

  /* USER CODE BEGIN TIM14_Init 1 */

  /* USER CODE END TIM14_Init 1 */
  htim14.Instance = TIM14;
  htim14.Init.Prescaler = 47;
  htim14.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim14.Init.Period = 999;
  htim14.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim14.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim14) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM14_Init 2 */

  /* USER CODE END TIM14_Init 2 */
}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* tim_baseHandle) {
  if (tim_baseHandle->Instance == TIM2) {
  } else if (tim_baseHandle->Instance == TIM14) {
    /* USER CODE BEGIN TIM14_MspInit 0 */

    /* USER CODE END TIM14_MspInit 0 */
    /* TIM14 clock enable */
    __HAL_RCC_TIM14_CLK_ENABLE();

    /* TIM14 interrupt Init */
    HAL_NVIC_SetPriority(TIM14_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM14_IRQn);
    /* USER CODE BEGIN TIM14_MspInit 1 */

    /* USER CODE END TIM14_MspInit 1 */
  }
}

void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef* tim_encoderHandle) {
  GPIO_InitTypeDef GPIO_InitStruct{};
  if (tim_encoderHandle->Instance == TIM3) {
    /* USER CODE BEGIN TIM3_MspInit 0 */

    /* USER CODE END TIM3_MspInit 0 */
    /* TIM3 clock enable */
    __HAL_RCC_TIM3_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM3 GPIO Configuration
    PA6     ------> TIM3_CH1
    PA7     ------> TIM3_CH2
    */
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM3;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* TIM3 interrupt Init */
    HAL_NVIC_SetPriority(TIM3_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
    /* USER CODE BEGIN TIM3_MspInit 1 */

    /* USER CODE END TIM3_MspInit 1 */
  }
}
void HAL_TIM_MspPostInit(TIM_HandleTypeDef* timHandle) {
  // GPIO_InitTypeDef GPIO_InitStruct{};
  if (timHandle->Instance == TIM1) {
    /* USER CODE BEGIN TIM1_MspPostInit 0 */

    /* USER CODE END TIM1_MspPostInit 0 */

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM1 GPIO Configuration
    PB13     ------> TIM1_CH1N
    PB14     ------> TIM1_CH2N
    PB15     ------> TIM1_CH3N
    PA8     ------> TIM1_CH1
    PA9     ------> TIM1_CH2
    PA10     ------> TIM1_CH3
    */

    /* USER CODE BEGIN TIM1_MspPostInit 1 */

    /* USER CODE END TIM1_MspPostInit 1 */
  }
}

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* tim_baseHandle) {
  if (tim_baseHandle->Instance == TIM1) {
    /* USER CODE BEGIN TIM1_MspDeInit 0 */

    /* USER CODE END TIM1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM1_CLK_DISABLE();

    /**TIM1 GPIO Configuration
    PB12     ------> TIM1_BKIN
    PB13     ------> TIM1_CH1N
    PB14     ------> TIM1_CH2N
    PB15     ------> TIM1_CH3N
    PA8     ------> TIM1_CH1
    PA9     ------> TIM1_CH2
    PA10     ------> TIM1_CH3
    PA12     ------> TIM1_ETR
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);

    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_12);

    /* TIM1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(TIM1_BRK_UP_TRG_COM_IRQn);
    HAL_NVIC_DisableIRQ(TIM1_CC_IRQn);
    /* USER CODE BEGIN TIM1_MspDeInit 1 */

    /* USER CODE END TIM1_MspDeInit 1 */
  } else if (tim_baseHandle->Instance == TIM2) {
    /* USER CODE BEGIN TIM2_MspDeInit 0 */

    /* USER CODE END TIM2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM2_CLK_DISABLE();

    /**TIM2 GPIO Configuration
    PA0     ------> TIM2_CH1
    PA1     ------> TIM2_CH2
    PA2     ------> TIM2_CH3
    */
    HAL_GPIO_DeInit(GPIOA, HallA_Pin | HallB_Pin | HallC_Pin);

    /* USER CODE BEGIN TIM2_MspDeInit 1 */

    /* USER CODE END TIM2_MspDeInit 1 */
  } else if (tim_baseHandle->Instance == TIM14) {
    /* USER CODE BEGIN TIM14_MspDeInit 0 */

    /* USER CODE END TIM14_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM14_CLK_DISABLE();

    /* TIM14 interrupt Deinit */
    HAL_NVIC_DisableIRQ(TIM14_IRQn);
    /* USER CODE BEGIN TIM14_MspDeInit 1 */

    /* USER CODE END TIM14_MspDeInit 1 */
  }
}

void HAL_TIM_Encoder_MspDeInit(TIM_HandleTypeDef* tim_encoderHandle) {
  if (tim_encoderHandle->Instance == TIM3) {
    /* USER CODE BEGIN TIM3_MspDeInit 0 */

    /* USER CODE END TIM3_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM3_CLK_DISABLE();

    /**TIM3 GPIO Configuration
    PA6     ------> TIM3_CH1
    PA7     ------> TIM3_CH2
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_6 | GPIO_PIN_7);

    /* TIM3 interrupt Deinit */
    HAL_NVIC_DisableIRQ(TIM3_IRQn);
    /* USER CODE BEGIN TIM3_MspDeInit 1 */

    /* USER CODE END TIM3_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
