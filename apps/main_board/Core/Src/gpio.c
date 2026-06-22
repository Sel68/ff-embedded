/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    gpio.c
 * @brief   This file provides code for the configuration
 *          of all used GPIO pins.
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
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins
     PH0-OSC_IN (PH0)   ------> RCC_OSC_IN
*/
void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RADIO_PWR_GPIO_Port, RADIO_PWR_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOF, FEM_CPS_Pin | FEM_CRX_Pin | FEM_CTX_Pin, GPIO_PIN_RESET);

  HAL_GPIO_WritePin(RADIO_CS_GPIO_Port, RADIO_CS_Pin | RADIO_RST_Pin, GPIO_PIN_SET);

  HAL_GPIO_WritePin(SMB_RST_GPIO_Port, SMB_RST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_12 | LED2_Pin | LED1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : RADIO_CS_Pin */
  GPIO_InitStruct.Pin = FEM_CPS_Pin | FEM_CRX_Pin | FEM_CTX_Pin | RADIO_CS_Pin | RADIO_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RADIO_CS_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = RADIO_PWR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RADIO_PWR_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PC4 */
  GPIO_InitStruct.Pin = RADIO_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(RADIO_IRQ_GPIO_Port, &GPIO_InitStruct);
  HAL_NVIC_SetPriority(EXTI14_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI14_IRQn);

  /*Configure GPIO pin : PC5 */
  GPIO_InitStruct.Pin = RADIO_BUSY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(RADIO_BUSY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LED2_Pin LED1_Pin */
  GPIO_InitStruct.Pin = LED2_Pin | LED1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = SMB_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SMB_RST_GPIO_Port, &GPIO_InitStruct);

  // Pattern Detection PCB (Color Sensors)
  HAL_GPIO_WritePin(COLOR_DET_GPIO_Port,
                    COLOR_DET_LED1_Pin | COLOR_DET_LED2_Pin | COLOR_DET_LED3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : PG5 PG6 PG7 */
  GPIO_InitStruct.Pin = COLOR_DET_LED1_Pin | COLOR_DET_LED2_Pin | COLOR_DET_LED3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(COLOR_DET_GPIO_Port, &GPIO_InitStruct);

    // IMU Sensor
  HAL_GPIO_WritePin(IMU_GPIO_Port, IMU_LED1_Pin, GPIO_PIN_SET); 

  GPIO_InitStruct.Pin = IMU_LED1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(IMU_GPIO_Port, &GPIO_InitStruct);

  // Magnetometer Sensor
  HAL_GPIO_WritePin(MAG_GPIO_Port, MAG_LED1_Pin, GPIO_PIN_SET); 

  GPIO_InitStruct.Pin = MAG_LED1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MAG_GPIO_Port, &GPIO_InitStruct);

    // Configure the GPIO pins for the radio
  HAL_GPIO_WritePin(GPIOB,
                    RADIO_PWR_Pin | FEM_CPS_Pin | FEM_CRX_Pin | FEM_CTX_Pin | FEM_ANTSEL_Pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(RADIO_GPIO_Port, RADIO_CS_Pin | RADIO_RST_Pin, GPIO_PIN_SET);

  GPIO_InitStruct.Pin = RADIO_PWR_Pin | RADIO_CS_Pin | RADIO_RST_Pin | FEM_CPS_Pin | FEM_CRX_Pin |
                        FEM_CTX_Pin | FEM_ANTSEL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RADIO_GPIO_Port, &GPIO_InitStruct);
}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
