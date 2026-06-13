/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (Bare-Metal Sequential Multi-Sensor)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"
#include <string.h>
#include <stdio.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
extern I2C_HandleTypeDef hi2c2;
extern UART_HandleTypeDef huart8;
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    uint8_t  channel;
    uint8_t  present;
    uint16_t clear;
    uint16_t red;
    uint16_t green;
    uint16_t blue;
} TCS34727_Data_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TCA9548A_ADDR           (0x70 << 1)
#define TCS34727_ADDR           (0x29 << 1)

#define TCS34727_ENABLE         0x80
#define TCS34727_ATIME          0x81
#define TCS34727_CONTROL        0x8F
#define TCS34727_CDATAL         0xB4

#define TCS34727_ENABLE_PON     0x01
#define TCS34727_ENABLE_AEN     0x02

#define NUM_SENSORS             8       // Scan all 8 TCA9548A channels
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
TCS34727_Data_t sensor_data[NUM_SENSORS];
char            sensor_summary[512];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void TCA9548A_SelectChannel(uint8_t channel)
{
    uint8_t config = (channel > 7) ? 0x00 : (uint8_t)(1 << channel);
    HAL_I2C_Master_Transmit(&hi2c2, TCA9548A_ADDR, &config, 1, 10);
}

static HAL_StatusTypeDef TCS34727_WriteReg(uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = { reg, value };
    return HAL_I2C_Master_Transmit(&hi2c2, TCS34727_ADDR, buf, 2, 10);
}

static HAL_StatusTypeDef TCS34727_ReadReg(uint8_t reg, uint8_t *data, uint16_t len)
{
    if (HAL_I2C_Master_Transmit(&hi2c2, TCS34727_ADDR, &reg, 1, 10) != HAL_OK)
        return HAL_ERROR;
    return HAL_I2C_Master_Receive(&hi2c2, TCS34727_ADDR, data, len, 10);
}

static HAL_StatusTypeDef TCS34727_Init(void)
{
    if (TCS34727_WriteReg(TCS34727_ENABLE, TCS34727_ENABLE_PON) != HAL_OK)
        return HAL_ERROR;
    HAL_Delay(3);

    if (TCS34727_WriteReg(TCS34727_ENABLE, TCS34727_ENABLE_PON | TCS34727_ENABLE_AEN) != HAL_OK)
        return HAL_ERROR;

    TCS34727_WriteReg(TCS34727_ATIME,   0xEB);  // ~50ms integration time
    TCS34727_WriteReg(TCS34727_CONTROL, 0x00);  // 1x gain

    return HAL_OK;
}

static HAL_StatusTypeDef TCS34727_ReadRGBC(TCS34727_Data_t *out)
{
    uint8_t raw[8];
    if (TCS34727_ReadReg(TCS34727_CDATAL, raw, 8) != HAL_OK)
        return HAL_ERROR;

    out->clear = (uint16_t)((raw[1] << 8) | raw[0]);
    out->red   = (uint16_t)((raw[3] << 8) | raw[2]);
    out->green = (uint16_t)((raw[5] << 8) | raw[4]);
    out->blue  = (uint16_t)((raw[7] << 8) | raw[6]);
    return HAL_OK;
}

void ColorSensors_InitAll(void)
{
    TCA9548A_SelectChannel(0xFF);   // Disable all channels first
    HAL_Delay(10);

    for (uint8_t i = 0; i < NUM_SENSORS; i++)
    {
        sensor_data[i].channel = i;
        sensor_data[i].present = 0;
        sensor_data[i].clear   = 0;
        sensor_data[i].red     = 0;
        sensor_data[i].green   = 0;
        sensor_data[i].blue    = 0;

        TCA9548A_SelectChannel(i);
        HAL_Delay(10);

        for (uint8_t retry = 0; retry < 3; retry++)
        {
            if (HAL_I2C_IsDeviceReady(&hi2c2, TCS34727_ADDR, 3, 20) == HAL_OK)
            {
                if (TCS34727_Init() == HAL_OK)
                    sensor_data[i].present = 1;
                break;
            }
            HAL_Delay(5);
        }

        TCA9548A_SelectChannel(0xFF);
        HAL_Delay(5);
    }

    HAL_Delay(60);  // Wait for first integration cycle
}

void ColorSensors_ReadAll(void)
{
    char line[80];

    for (uint8_t i = 0; i < NUM_SENSORS; i++)
    {
        TCA9548A_SelectChannel(0xFF);
        HAL_Delay(2);
        TCA9548A_SelectChannel(i);
        HAL_Delay(10);

        if (sensor_data[i].present)
        {
            if (TCS34727_ReadRGBC(&sensor_data[i]) == HAL_OK)
            {
                // Format the values as "r,g,b\r\n"
                snprintf(line, sizeof(line), "%u,%u,%u\r\n",
                         sensor_data[i].red,
                         sensor_data[i].green,
                         sensor_data[i].blue);

                // Transmit the string over UART8
                HAL_UART_Transmit(&huart8, (uint8_t*)line, strlen(line), 100);
            }
            else
            {
                sensor_data[i].present = 0;     // Mark offline, re-detect next cycle
            }
        }
        else
        {
            // Keep retrying absent channels every read cycle
            if (HAL_I2C_IsDeviceReady(&hi2c2, TCS34727_ADDR, 3, 20) == HAL_OK)
            {
                if (TCS34727_Init() == HAL_OK)
                {
                    sensor_data[i].present = 1;
                    HAL_Delay(60);
                }
            }
        }
    }

    TCA9548A_SelectChannel(0xFF);   // Disable all when done
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_I2C2_Init();
  MX_UART8_Init();
  /* USER CODE BEGIN 2 */
  // Power the illumination LEDs 
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_RESET); 
  
  // Discover and initialize color chips sequentially
  ColorSensors_InitAll(); 
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      ColorSensors_ReadAll(); 
      HAL_Delay(50); 
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 200;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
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
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
