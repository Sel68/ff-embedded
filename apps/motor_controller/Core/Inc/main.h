/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.h
 * @brief          : Header for main.c file.
 *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f0xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define HallA_Pin GPIO_PIN_0
#define HallA_GPIO_Port GPIOA
#define HallB_Pin GPIO_PIN_1
#define HallB_GPIO_Port GPIOA
#define HallC_Pin GPIO_PIN_2
#define HallC_GPIO_Port GPIOA

#define M1_VOL_Pin GPIO_PIN_3
#define M1_VOL_GPIO_Port GPIOA

#define M1_CURR_Pin GPIO_PIN_4
#define M1_CURR_GPIO_Port GPIOA

#define OC_SEL_Pin GPIO_PIN_11
#define OC_SEL_GPIO_Port GPIOA

#define STBY_2_Pin GPIO_PIN_6
#define STBY_2_GPIO_Port GPIOF
#define STBY_1_Pin GPIO_PIN_7
#define STBY_1_GPIO_Port GPIOF

#define LED_Pin GPIO_PIN_7
#define LED_GPIO_Port GPIOB

#define TIM1_CH1_Pin GPIO_PIN_8
#define TIM1_CH2_Pin GPIO_PIN_9
#define TIM1_CH3_Pin GPIO_PIN_10
#define TIM1_CH4_Pin GPIO_PIN_11
#define TIM1_CHx_Port GPIOA

#define TIM1_BKIN_Pin GPIO_PIN_12
#define TIM1_CH1N_Pin GPIO_PIN_13
#define TIM1_CH2N_Pin GPIO_PIN_14
#define TIM1_CH3N_Pin GPIO_PIN_15
#define TIM1_CHxN_Port GPIOB

#define USART1_TX_Pin GPIO_PIN_14
#define USART1_RX_Pin GPIO_PIN_15
#define USART1_Port GPIOA

#define Encoder_A_Pin GPIO_PIN_6
#define Encoder_B_Pin GPIO_PIN_7
#define Encoder_Port GPIOA
/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
