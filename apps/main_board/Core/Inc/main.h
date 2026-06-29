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
#include "stm32h7xx_hal.h"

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
#define LED2_Pin GPIO_PIN_14
#define LED2_GPIO_Port GPIOE
#define LED1_Pin GPIO_PIN_15
#define LED1_GPIO_Port GPIOE

// RADIO
#define RADIO_GPIO_Port GPIOB
#define RADIO_CS_Pin GPIO_PIN_10
#define RADIO_CS_GPIO_Port GPIOF
#define RADIO_IRQ_Pin GPIO_PIN_5
#define RADIO_IRQ_GPIO_Port GPIOC
#define RADIO_BUSY_Pin GPIO_PIN_4
#define RADIO_BUSY_GPIO_Port GPIOC
#define RADIO_PWR_Pin GPIO_PIN_2
#define RADIO_PWR_GPIO_Port GPIOB
#define RADIO_RST_Pin GPIO_PIN_12
#define RADIO_RST_GPIO_Port GPIOF

// ANTENNA
#define FEM_CPS_Pin GPIO_PIN_3
#define FEM_CRX_Pin GPIO_PIN_4
#define FEM_CTX_Pin GPIO_PIN_5
#define FEM_GPIO_Port GPIOF

// TO PROGRAM THE POWER BOARD MCUs
#define SMB_RST_Pin GPIO_PIN_13
#define SMB_RST_GPIO_Port GPIOG

// PATTERN DETECTION
#define COLOR_DET_LED3_Pin GPIO_PIN_7
#define COLOR_DET_LED2_Pin GPIO_PIN_6
#define COLOR_DET_LED1_Pin GPIO_PIN_5
#define COLOR_DET_GPIO_Port GPIOG

// IMU Sensor
#define IMU_LED1_Pin GPIO_PIN_7
#define IMU_GPIO_Port GPIOB

// Magnetometer Sensor
#define MAG_LED1_Pin GPIO_PIN_13
#define MAG_GPIO_Port GPIOC

// Kicker Board
#define KICK_CHG_Pin GPIO_PIN_11
#define KICK_CHG_GPIO_Port GPIOG
#define KICK_DONE_Pin GPIO_PIN_10
#define KICK_DONE_GPIO_Port GPIOG
#define KICK_DIS1_Pin GPIO_PIN_0   // TODO: Update with correct Pin
#define KICK_DIS1_GPIO_Port GPIOA  // TODO: Update with correct Port
#define KICK_DIS2_Pin GPIO_PIN_1   // TODO: Update with correct Pin
#define KICK_DIS2_GPIO_Port GPIOA  // TODO: Update with correct Port

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
