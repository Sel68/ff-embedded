/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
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
#include "main.h"

#include "adc.h"
#include "dma.h"
#include "gpio.h"
#include "iwdg.h"
#include "tim.h"
#include "usart.h"
#include "wwdg.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "DmaUart.h"
#include "bldc.h"
#include "stdio.h"
#include "string.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// pick a free timer — TIM14, TIM3, whatever you're not using.
// Timer clock = 48 MHz → prescaler 47 → 1 MHz → 1 tick = 1 µs
static TIM_HandleTypeDef htim_us;
void DelayUsInit(void) {
  __HAL_RCC_TIM16_CLK_ENABLE();
  htim_us.Instance = TIM16;
  htim_us.Init.Prescaler = 48 - 1;  // 48 MHz / 48 = 1 MHz
  htim_us.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim_us.Init.Period = 0xFFFF;  // free-running
  htim_us.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  HAL_TIM_Base_Init(&htim_us);
  HAL_TIM_Base_Start(&htim_us);
}

static inline void DelayUs(uint16_t us) {
  uint16_t start = __HAL_TIM_GET_COUNTER(&htim_us);
  while ((uint16_t)(__HAL_TIM_GET_COUNTER(&htim_us) - start) < us) {
  }
}
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
bool keep_printing = true;
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM2_Init();
  // MX_TIM3_Init();
  // MX_TIM1_Init();
  // MX_ADC_Init();
  MX_IWDG_Init();
  MX_WWDG_Init();
  MX_USART1_UART_Init();
  // MX_TIM14_Init();
  DelayUsInit();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  DMA_UART_Init(&huart1);
  int counter = 0;

  // Wait until main board reinitializes its uart. If you send too fast, it will cause
  // overrun/noise error on main board
  HAL_Delay(2000);

  bool sanity_test = false;

  if (!sanity_test) BLDC_Init();
  // char msg[] = "HELLO FROM MOTORS\r\n";
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (sanity_test) {
      char msg[60];
      int n = snprintf(msg, sizeof(msg), "[Motor3::Main]: Hello %d\r\n", counter++);
      DMA_UART_Send((uint8_t*)msg, (uint16_t)n);
      DelayUs(300);
      continue;
    }

    while (hallLogHead != hallLogTail) {
      HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
      uint8_t sector = hallLogBuf[hallLogHead];
      hallLogHead = (hallLogHead + 1) % HALL_LOG_SIZE;
      char msg1[16];
      int n = snprintf(msg1, sizeof(msg1), "hall %u\r\n", sector);
      DMA_UART_Send((uint8_t*)msg1, (uint16_t)n);

      char msg[96];
      int32_t speed_whole = g_speed_mrad_s / 1000;
      int32_t speed_frac = g_speed_mrad_s % 1000;
      if (speed_frac < 0) speed_frac = -speed_frac;
      n = snprintf(msg, sizeof(msg), "VOLT=%u CURR=%u CURR_SPEED=%ld.%03ld CURR_ENC=%ld\r\n",
                   g_adc_voltage_raw, g_adc_current_raw, (long)speed_whole, (long)speed_frac,
                   (long)TIM3->CNT);
      DMA_UART_Send((uint8_t*)msg, (uint16_t)n);
    }

    // if (breakFaultPending) {
    //   breakFaultPending = 0;
    //   DMA_UART_Send((uint8_t*)"BREAK FAULT\r\n", 13);
    // }
    // if (adcFaultPending) {
    //   adcFaultPending = 0;
    //   DMA_UART_Send((uint8_t*)"ADC OVERCURRENT\r\n", 17);
    // }
    // if (s_fault_active) {
    //   if (keep_printing) DMA_UART_Send((uint8_t*)"SFA ACTIVERRENT\r\n", 17);
    //   keep_printing = false;
    // }
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI | RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t* file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
