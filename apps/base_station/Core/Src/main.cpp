#include "main.h"

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "Sx1280Port.h"
#include "Timer.h"
#include "Timing.h"
#include "Uart.h"
#include "cmsis_os.h"
#include "gpio.h"
#include "spi.h"
#include "tim.h"
#include "w5500_port.h"

void SystemClock_Config(void);
void MX_FREERTOS_Init(void);

volatile TaskHandle_t waiting_task = NULL;
bool enabled_rtos = false;

int main(void) {
  RegisterClock(GetUs);
  RegisterUartTransmitFunction(HALUartTransmitFunction);
  HAL_Init();
  MicrosecondTimerInit();

  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_TIM2_Init();

  if (!W5500_init(&w5500_port_def)) {
    UART_PRINT("[BaseStation::Main]: Error initializing w5500\r\n");
    Error_Handler();
  }

  enabled_rtos = true;

  osKernelInitialize();
  MX_FREERTOS_Init();
  osKernelStart();

  int count = 0;
  uint32_t t_curr = 0;

  while (1) {
    t_curr = GetUs();
    UART_PRINTF("[Main]: %d, %d\r\n", ++count, t_curr);

    // DelayMicros(1000 * 1000);
    // HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);

    // HAL_Delay(1);
  }
}

void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
   */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType =
      RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
    Error_Handler();
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance == TIM6) {
    HAL_IncTick();
  } else if (htim->Instance == TIM2) {
    BaseType_t hpw = pdFALSE;
    TaskHandle_t t = waiting_task;
    waiting_task = NULL;
    if (t) vTaskNotifyGiveFromISR(t, &hpw);
    portYIELD_FROM_ISR(hpw);
  }
}

void Error_Handler(void) {
  __disable_irq();
  while (1) {
  }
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
