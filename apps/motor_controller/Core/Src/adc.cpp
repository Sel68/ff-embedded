/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    adc.c
 * @brief   This file provides code for the configuration
 *          of the ADC instances.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "adc.h"
#include "Motor.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

/* ADC init function */
void MX_ADC_Init(void) {
  /* USER CODE BEGIN ADC_Init 0 */

  // __HAL_RCC_ADC1_CLK_ENABLE();
  RCC->APB2ENR |= RCC_APB2ENR_ADCEN;

  // select 12MHz PCLK as source
  //   hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  ADC1->CFGR2 = ADC_CFGR2_JITOFFDIV4;

  // do ADC calibration
  // HAL_ADCEx_Calibration_Start(&hadc1);
  ADC1->CR = ADC_CR_ADCAL;
  while (ADC1->CR & ADC_CR_ADCAL);

  // __HAL_RCC_GPIOA_CLK_ENABLE();
  RCC->AHBENR |= RCC_AHBENR_GPIOAEN;
  
  /**ADC GPIO Configuration
  PA3     ------> ADC_IN3
  PA4     ------> ADC_IN4
  */
  GPIO_InitTypeDef GPIO_InitStruct{};
  GPIO_InitStruct.Pin = M1_VOL_Pin | M1_CURR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  ADC1->ISR = ADC_ISR_ADRDY;
  ADC1->CR = ADC_CR_ADEN;
  while ((ADC1->ISR & ADC_ISR_ADRDY) == 0);

  // enable temperature sensor
  ADC->CCR |= ADC_CCR_TSEN;

  //   sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  ADC1->SMPR = 0;                    // 1.5 ADC clock cycles sampling time

  // sConfig.Channel = ADC_CHANNEL_4;
  ADC1->CHSELR = ADC_CHSELR_CHSEL4;  // channel 4 (motor current)

  // clear all flags
  ADC1->ISR = 0xFF;
  ADC1->IER = 0;

  // DMA enabled (continuous mode upon trigger), external trigger TRG1 (TIM1_CC4)
  // rising edge, overwrite old data

  // __HAL_RCC_DMA1_CLK_ENABLE();
  // hdma_adc1.Instance = DMA1_Channel1;
  // hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
  // hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
  // hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
  // hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;  // 16-bit
  // hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;     // 16-bit
  // hdma_adc1.Init.Mode = DMA_CIRCULAR;
  // hdma_adc1.Init.Priority = DMA_PRIORITY_HIGH;

  ADC1->CFGR1 =
      ADC_CFGR1_OVRMOD | ADC_CFGR1_DMAEN | ADC_CFGR1_EXTSEL_0 | ADC_CFGR1_EXTEN_0 | ADC_CFGR1_CONT;
  // ADC, high priority, memory increment, peripheral to memory, 16bit data size, circular mode
  DMA1_Channel1->CCR =
      DMA_CCR_MINC | DMA_CCR_PL_1 | DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_0 | DMA_CCR_CIRC;
  DMA1_Channel1->CMAR = (uint32_t)motor.dma_current_data;
  DMA1_Channel1->CPAR = (uint32_t)&ADC1->DR;
  DMA1_Channel1->CNDTR = motor.num_current_samples;

  DMA1->IFCR = DMA_IFCR_CGIF1;

  DMA1_Channel1->CCR |= DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;

  NVIC_SetPriority(DMA1_Channel1_IRQn, 2);
  NVIC_EnableIRQ(DMA1_Channel1_IRQn);

  NVIC_SetPriority(ADC1_IRQn, 1);
  HAL_NVIC_EnableIRQ(ADC1_IRQn);

  ADC1->CR |= ADC_CR_ADSTART;

  /* USER CODE BEGIN ADC_Init 2 */
  /* USER CODE END ADC_Init 2 */
}

void HAL_ADC_MspDeInit(ADC_HandleTypeDef* adcHandle) {
  if (adcHandle->Instance == ADC1) {
    /* USER CODE BEGIN ADC1_MspDeInit 0 */

    /* USER CODE END ADC1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_ADC1_CLK_DISABLE();

    /**ADC GPIO Configuration
    PA3     ------> ADC_IN3
    PA4     ------> ADC_IN4
    */
    HAL_GPIO_DeInit(GPIOA, M1_VOL_Pin | M1_CURR_Pin);

    /* ADC1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(ADC1_IRQn);
    /* USER CODE BEGIN ADC1_MspDeInit 1 */

    /* USER CODE END ADC1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
