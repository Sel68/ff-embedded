/*
  ADC:
    ADC1 Channel 4:  Motor current
    ADC1 Channel 3:  Bus voltage
    ADC1 Channel 16: Temperature

  DMA:
    DMA1 Channel 1: ADC             (High Priority)
    DMA1 Channel 2: USART 1 TX      (Medium Priority)
    DMA1 Channel 3: USART 1 RX      (Low Priority)
    DMA1 Channel 4: TIM1_CH4        (Very High Priority)    (ADC Trigger & Encoder Capturer)

  Timers:
  TIM6  = SysTick
  TIM1  = PWM           Motor Control and ADC
  TIM2  = Hall
  TIM3  = Encoder
  TIM14 = Speed Loop
  TIM16 = Free 1 MHz counter
  TIM17 = Nothing
*/

#include "main.h"

#include <stdio.h>
#include <string.h>

#include "DmaUart.h"
#include "Motor.h"
#include "Uart.h"
#include "adc.h"
#include "dma.h"
#include "gpio.h"
#include "iwdg.h"
#include "tim.h"
#include "usart.h"
#include "wwdg.h"

void SystemClock_Config(void);

int main(void) {
  HAL_Init();
  SystemClock_Config();

  LedInit();
  UARTInit();
  // MX_TIM2_Init();
  // MX_TIM1_Init();
  // MX_TIM3_Init();
  // MX_ADC_Init();
  // MX_IWDG_Init(); REFRESH?
  // MX_WWDG_Init();
  // MX_TIM14_Init();
  // MX_TIM17_Init();
  // SystemTime::DelayUsInit();

  // Wait until main board reinitializes its uart. If you send too fast, it will cause
  // overrun/noise error on main board
  HAL_Delay(2000);

  // motor.Init();
  // SysTick interrupts every 1ms to increment the time. We never use HAL time, so disable this
  // interrupt
  // HAL_SuspendTick();

  while (1) {
    // motor.ControlStep();
    UART_PRINTF("Hello from motor\r\n");
  }
}

void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct{};
  RCC_ClkInitTypeDef RCC_ClkInitStruct{};
  RCC_PeriphCLKInitTypeDef PeriphClkInit{};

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
