// /* USER CODE BEGIN Header */
// /**
//  ******************************************************************************
//  * @file           : main.c
//  * @brief          : Main program body
//  ******************************************************************************
//  * @attention
//  *
//  * Copyright (c) 2026 STMicroelectronics.
//  * All rights reserved.
//  *
//  * This software is licensed under terms that can be found in the LICENSE file
//  * in the root directory of this software component.
//  * If no LICENSE file comes with this software, it is provided AS-IS.
//  *
//  ******************************************************************************
//  */
// /* USER CODE END Header */
// /* Includes ------------------------------------------------------------------*/
// #include "main.h"
// #include "adc.h"
// #include "dma.h"
// #include "usart.h"
// #include "gpio.h"

// /* Private includes ----------------------------------------------------------*/
// /* USER CODE BEGIN Includes */
// #include "Uart.h"
// #include "string.h"
// #include "stdio.h"
// /* USER CODE END Includes */

// /* Private typedef -----------------------------------------------------------*/
// /* USER CODE BEGIN PTD */

// /* USER CODE END PTD */

// /* Private define ------------------------------------------------------------*/
// /* USER CODE BEGIN PD */

// /* USER CODE END PD */

// /* Private macro -------------------------------------------------------------*/
// /* USER CODE BEGIN PM */

// /* USER CODE END PM */

// /* Private variables ---------------------------------------------------------*/

// /* USER CODE BEGIN PV */
// #define IR_EMIT_GATES_Port GPIOB
// #define IR_EMIT_GATES (IR_LED1_Pin | IR_LED2_Pin | IR_LED3_Pin | IR_LED4_Pin | IR_LED5_Pin)
// /* USER CODE END PV */

// /* Private function prototypes -----------------------------------------------*/
// void SystemClock_Config(void);
// /* USER CODE BEGIN PFP */

// /* USER CODE END PFP */

// /* Private user code ---------------------------------------------------------*/
// /* USER CODE BEGIN 0 */
// // GLOBAL - visible to both main() and the callback

// volatile uint8_t adc_ready = 0;
// uint16_t adc_buf[7];
// uint16_t adc_snapshot[7];

// void HALUartTransmitFunction(const uint8_t* data, uint16_t len) {
//   HAL_UART_Transmit(&huart1, (uint8_t*)data, len, 1000);
// }

// void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
//   // Safe to read here - DMA just finished, hasn't started next sweep yet
//   memcpy(adc_snapshot, adc_buf, sizeof(adc_snapshot));
//   adc_ready = 1;
// }

// // Define individual emitter pins
// const uint16_t emitter_pins[5] = {IR_LED1_Pin,  // paired with IR receiver 1
//                                   IR_LED2_Pin, IR_LED3_Pin, IR_LED4_Pin, IR_LED5_Pin};

// // adc_buf index for each receiver
// // CH0=idx0, CH1=idx1, CH3=idx2, CH5=idx3, CH6=idx4, CH8=idx5, CH9=idx6
// const uint8_t receiver_idx[5] = {1, 6, 2, 5, 3};  // map each IR to its adc_buf slot

// /* USER CODE END 0 */

// /**
//  * @brief  The application entry point.
//  * @retval int
//  */
// int main(void) {
//   /* USER CODE BEGIN 1 */

//   /* USER CODE END 1 */

//   /* MCU Configuration--------------------------------------------------------*/

//   /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
//   HAL_Init();

//   /* USER CODE BEGIN Init */

//   /* USER CODE END Init */

//   /* Configure the system clock */
//   SystemClock_Config();

//   /* USER CODE BEGIN SysInit */

//   /* USER CODE END SysInit */

//   /* Initialize all configured peripherals */
//   MX_GPIO_Init();
//   MX_DMA_Init();
//   MX_ADC_Init();
//   MX_USART1_UART_Init();
//   /* USER CODE BEGIN 2 */
//   RegisterUartTransmitFunction(HALUartTransmitFunction);
//   const char* boot_msg = "IR_CONTROLLER_BOOT_OK\r\n";
//   HAL_UART_Transmit(&huart1, (uint8_t*)boot_msg, strlen(boot_msg), 1000);
//   /* USER CODE END 2 */

//   /* Infinite loop */
//   /* USER CODE BEGIN WHILE */

//   // Calibrate
//   HAL_ADCEx_Calibration_Start(&hadc);
//   HAL_ADC_Start_DMA(&hadc, (uint32_t*)adc_buf, 7);

//   while (1) {
//     /* USER CODE END WHILE */

//     /* USER CODE BEGIN 3 */

//     int results[5];

//     for (int i = 0; i < 5; i++) {
//       // OFF - ambient snapshot
//       HAL_GPIO_WritePin(IR_EMIT_GATES_Port, IR_EMIT_GATES, GPIO_PIN_RESET);
//       HAL_Delay(5);
//       adc_ready = 0;
//       while (!adc_ready);
//       uint16_t off_val = adc_snapshot[receiver_idx[i]];

//       // ON - only THIS emitter
//       HAL_GPIO_WritePin(IR_EMIT_GATES_Port, emitter_pins[i], GPIO_PIN_SET);
//       HAL_Delay(5);
//       adc_ready = 0;
//       while (!adc_ready);
//       uint16_t on_val = adc_snapshot[receiver_idx[i]];

//       HAL_GPIO_WritePin(IR_EMIT_GATES_Port, emitter_pins[i], GPIO_PIN_RESET);

//       // Inverting opamp: off - on
//       results[i] = (int)off_val - (int)on_val;
//     }

//     char line[80];
//     int n = snprintf(line, sizeof(line), "IR,%d,%d,%d,%d,%d\r\n", results[0], results[1],
//                      results[2], results[3], results[4]);
//     HAL_UART_Transmit(&huart1, (uint8_t*)line, n, HAL_MAX_DELAY);

//     HAL_Delay(10);
//     /* USER CODE END 3 */
//   }
// }

// /**
//  * @brief System Clock Configuration
//  * @retval None
//  */
// void SystemClock_Config(void) {
//   RCC_OscInitTypeDef RCC_OscInitStruct = {0};
//   RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
//   RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

//   /** Initializes the RCC Oscillators according to the specified parameters
//    * in the RCC_OscInitTypeDef structure.
//    */
//   RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI14 | RCC_OSCILLATORTYPE_HSE;
//   RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
//   RCC_OscInitStruct.HSI14State = RCC_HSI14_ON;
//   RCC_OscInitStruct.HSI14CalibrationValue = 16;
//   RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
//   RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
//   RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
//   RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
//   if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
//     Error_Handler();
//   }

//   /** Initializes the CPU, AHB and APB buses clocks
//    */
//   RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
//   RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
//   RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
//   RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

//   if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) {
//     Error_Handler();
//   }
//   PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
//   PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
//   if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
//     Error_Handler();
//   }
// }

// /* USER CODE BEGIN 4 */

// /* USER CODE END 4 */

// /**
//  * @brief  This function is executed in case of error occurrence.
//  * @retval None
//  */
// void Error_Handler(void) {
//   /* USER CODE BEGIN Error_Handler_Debug */
//   /* User can add his own implementation to report the HAL error return state */
//   __disable_irq();
//   while (1) {
//   }
//   /* USER CODE END Error_Handler_Debug */
// }
// #ifdef USE_FULL_ASSERT
// /**
//  * @brief  Reports the name of the source file and the source line number
//  *         where the assert_param error has occurred.
//  * @param  file: pointer to the source file name
//  * @param  line: assert_param error line source number
//  * @retval None
//  */
// void assert_failed(uint8_t* file, uint32_t line) {
//   /* USER CODE BEGIN 6 */
//   /* User can add his own implementation to report the file name and line number,
//      ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
//   /* USER CODE END 6 */
// }
// #endif /* USE_FULL_ASSERT */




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
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Uart.h"
#include "string.h"
#include "stdio.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define N_ARRAY      5     /* 5 array receivers */
#define CAL_ROUNDS   64    /* baseline calibration averages at boot */
#define NOISE_GATE   15    /* delta below this is forced to 0 (post-baseline) */
#define BL_SHIFT     5     /* IIR baseline filter: new_bl = bl + (raw - bl) >> BL_SHIFT
                              shift=5 -> alpha ~= 1/32, very slow adaptation */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
#define IR_EMIT_GATES_Port GPIOB
#define IR_EMIT_GATES (IR_LED1_Pin | IR_LED2_Pin | IR_LED3_Pin | IR_LED4_Pin | IR_LED5_Pin)
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// GLOBAL - visible to both main() and the callback

volatile uint8_t adc_ready = 0;
uint16_t adc_buf[7];
uint16_t adc_snapshot[7];

void HALUartTransmitFunction(const uint8_t* data, uint16_t len) {
  HAL_UART_Transmit(&huart1, (uint8_t*)data, len, 1000);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
  // Safe to read here - DMA just finished, hasn't started next sweep yet
  memcpy(adc_snapshot, adc_buf, sizeof(adc_snapshot));
  adc_ready = 1;
}

// Define individual emitter pins
const uint16_t emitter_pins[5] = {IR_LED1_Pin,  // paired with IR receiver 1
                                  IR_LED2_Pin, IR_LED3_Pin, IR_LED4_Pin, IR_LED5_Pin};

// adc_buf index for each receiver
// CH0=idx0, CH1=idx1, CH3=idx2, CH5=idx3, CH6=idx4, CH8=idx5, CH9=idx6
const uint8_t receiver_idx[5] = {1, 6, 2, 5, 3};  // map each IR to its adc_buf slot

/* Adaptive baseline: starts from boot calibration, then slowly tracks ambient
   drift via IIR filter when readings are below the noise gate (i.e. "nothing
   present"). Stored left-shifted by BL_SHIFT for precision. */
static int32_t baseline_arr[N_ARRAY] = {0};

static void allEmittersOff(void) {
  HAL_GPIO_WritePin(IR_EMIT_GATES_Port, IR_EMIT_GATES, GPIO_PIN_RESET);
}

/* Measure ONE receiver with a 3-point differential chop:
   ambient(off) -> active(this emitter only) -> ambient(off) again.
   Averaging the two "off" reads cancels linear ambient-light drift/hum
   (e.g. 100/120Hz flicker) that a plain 2-point off/on read would pick up.
   Returns the raw (uncalibrated) magnitude - always >= 0. */
static int measureOneRaw(int i) {
  uint16_t amb1, act, amb2;

  allEmittersOff();
  HAL_Delay(1);
  adc_ready = 0;
  while (!adc_ready);
  amb1 = adc_snapshot[receiver_idx[i]];

  HAL_GPIO_WritePin(IR_EMIT_GATES_Port, emitter_pins[i], GPIO_PIN_SET);
  HAL_Delay(1);
  adc_ready = 0;
  while (!adc_ready);
  act = adc_snapshot[receiver_idx[i]];

  HAL_GPIO_WritePin(IR_EMIT_GATES_Port, emitter_pins[i], GPIO_PIN_RESET);
  HAL_Delay(1);
  adc_ready = 0;
  while (!adc_ready);
  amb2 = adc_snapshot[receiver_idx[i]];

  int amb_avg = ((int)amb1 + (int)amb2) / 2;
  int diff = (int)act - amb_avg;
  return (diff < 0) ? -diff : diff;
}

/* Boot-time baseline calibration: take CAL_ROUNDS measurements with nothing in
   front of the sensors and average, to establish each sensor's own "zero"
   noise floor (PCB/LED tolerances differ per channel). */
static void calibrateBaseline(void) {
  int32_t sum[N_ARRAY] = {0};

  for (int r = 0; r < CAL_ROUNDS; r++) {
    for (int i = 0; i < N_ARRAY; i++) {
      sum[i] += measureOneRaw(i);
    }
  }
  for (int i = 0; i < N_ARRAY; i++) {
    baseline_arr[i] = (sum[i] / CAL_ROUNDS) << BL_SHIFT;
  }
}

/* Slowly nudge the baseline towards the current raw reading, but ONLY when
   the filtered value is 0 (i.e. "nothing detected") - so a real object
   sitting in front of a sensor never gets absorbed into its own baseline. */
static void updateBaseline(const int raw[N_ARRAY], const int filtered[N_ARRAY]) {
  for (int i = 0; i < N_ARRAY; i++) {
    if (filtered[i] == 0) {
      int32_t raw_shifted = (int32_t)raw[i] << BL_SHIFT;
      baseline_arr[i] += (raw_shifted - baseline_arr[i]) >> BL_SHIFT;
    }
  }
}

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
  MX_ADC_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  RegisterUartTransmitFunction(HALUartTransmitFunction);
  const char* boot_msg = "IR_CONTROLLER_BOOT_OK\r\n";
  HAL_UART_Transmit(&huart1, (uint8_t*)boot_msg, strlen(boot_msg), 1000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  // Calibrate
  HAL_ADCEx_Calibration_Start(&hadc);
  HAL_ADC_Start_DMA(&hadc, (uint32_t*)adc_buf, 7);
  HAL_Delay(50);  // let DMA fill + stabilise before reading anything

  /* All emitters off before calibration, then establish each sensor's
     own noise floor with nothing present. */
  allEmittersOff();
  HAL_Delay(20);
  calibrateBaseline();

  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    int raw[N_ARRAY];
    for (int i = 0; i < N_ARRAY; i++) {
      raw[i] = measureOneRaw(i);
    }

    int results[N_ARRAY];
    static int smooth[N_ARRAY] = {0};
    for (int i = 0; i < N_ARRAY; i++) {
      int bl = (int)(baseline_arr[i] >> BL_SHIFT);
      int val = raw[i] - bl;
      if (val < NOISE_GATE) val = 0;

      /* IIR smoothing filter: alpha ~= 1/4, knocks down beating/flicker jitter */
      smooth[i] = smooth[i] + ((val - smooth[i]) >> 2);
      results[i] = smooth[i];
    }

    /* Adapt baseline slowly for channels currently reading "nothing" */
    updateBaseline(raw, results);

    char line[80];
    int n = snprintf(line, sizeof(line), "IR,%d,%d,%d,%d,%d\r\n", results[0], results[1],
                     results[2], results[3], results[4]);
    HAL_UART_Transmit(&huart1, (uint8_t*)line, n, HAL_MAX_DELAY);

    HAL_Delay(10);
    /* USER CODE END 3 */
  }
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI14 | RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSI14State = RCC_HSI14_ON;
  RCC_OscInitStruct.HSI14CalibrationValue = 16;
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