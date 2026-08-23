#include "Peripherals.h"

void GPIOInitStruct(GPIO_TypeDef* port, uint32_t pin = 0, uint32_t mode = 0,
                    uint32_t pull = 0, uint32_t speed = 0,
                    uint32_t alternate = 0) {
  GPIO_InitTypeDef GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = pin;
  GPIO_InitStruct.Mode = mode;
  GPIO_InitStruct.Pull = pull;
  GPIO_InitStruct.Speed = speed;
  GPIO_InitStruct.Alternate = alternate;
  HAL_GPIO_Init(port, &GPIO_InitStruct);
}

void GPIOInit() {
  // LEDs
  GPIOInitStruct(LED1_GPIO_Port, LED2_Pin | LED1_Pin, GPIO_MODE_OUTPUT_PP,
                 GPIO_NOPULL, GPIO_SPEED_FREQ_VERY_HIGH);

  // IMU
  GPIOInitStruct(IMU_CS_GPIO_Port, IMU_CS_GPIO_Pin, GPIO_MODE_OUTPUT_PP,
                 GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);

  // Magnetometer
  GPIOInitStruct(MAG_GPIO_Port, MAG_LED1_Pin, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL,
                 GPIO_SPEED_FREQ_LOW);

  // Color Sensor LEDs
  GPIOInitStruct(COLOR_LED_GPIO_Port,
                 COLOR_LED1_Pin | COLOR_LED2_Pin | COLOR_LED3_Pin,
                 GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);

  // Color Sensor bit-banged I2C
  GPIOInitStruct(COLOR_I2C_GPIO_Port, COLOR_I2C_SCL_Pin | COLOR_I2C_SDA_Pin,
                 GPIO_MODE_OUTPUT_OD, GPIO_PULLUP, GPIO_SPEED_FREQ_LOW);

  // Power board MCUs reset
  GPIOInitStruct(SMB_RST_GPIO_Port, SMB_RST_Pin, GPIO_MODE_OUTPUT_PP,
                 GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);

  // Kicker board
  GPIOInitStruct(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_MODE_OUTPUT_PP,
                 GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);

  GPIOInitStruct(KICK_DIS1_GPIO_Port, KICK_DIS1_Pin, GPIO_MODE_AF_PP,
                 GPIO_NOPULL, GPIO_SPEED_FREQ_HIGH, GPIO_AF9_TIM13);

  GPIOInitStruct(KICK_DIS2_GPIO_Port, KICK_DIS2_Pin, GPIO_MODE_AF_PP,
                 GPIO_NOPULL, GPIO_SPEED_FREQ_HIGH, GPIO_AF9_TIM14);

  GPIOInitStruct(KICK_DONE_GPIO_Port, KICK_DONE_Pin, GPIO_MODE_INPUT,
                 GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);
  GPIOInitStruct(KICK_NSS_GPIO_Port, KICK_NSS_Pin, GPIO_MODE_OUTPUT_PP,
                 GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);

  // Radio
  GPIOInitStruct(RADIO_CS_GPIO_Port, RADIO_CS_Pin | RADIO_RST_Pin,
                 GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);

  GPIOInitStruct(FEM_GPIO_Port, FEM_CPS_Pin | FEM_CRX_Pin | FEM_CTX_Pin,
                 GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);

  GPIOInitStruct(RADIO_PWR_GPIO_Port, RADIO_PWR_Pin, GPIO_MODE_OUTPUT_PP,
                 GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);

  GPIOInitStruct(RADIO_IRQ_GPIO_Port, RADIO_IRQ_Pin, GPIO_MODE_IT_RISING,
                 GPIO_PULLDOWN, GPIO_SPEED_FREQ_LOW);
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  GPIOInitStruct(RADIO_BUSY_GPIO_Port, RADIO_BUSY_Pin, GPIO_MODE_IT_FALLING,
                 GPIO_PULLUP, GPIO_SPEED_FREQ_LOW);
  HAL_NVIC_SetPriority(EXTI4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  // UART1
  GPIOInitStruct(GPIOA, GPIO_PIN_9 | GPIO_PIN_10, GPIO_MODE_AF_PP, GPIO_NOPULL,
                 GPIO_SPEED_FREQ_HIGH, GPIO_AF7_USART1);

  // UART2
  GPIOInitStruct(GPIOA, GPIO_PIN_2 | GPIO_PIN_3, GPIO_MODE_AF_PP, GPIO_NOPULL,
                 GPIO_SPEED_FREQ_HIGH, GPIO_AF7_USART2);

  // UART3
  GPIOInitStruct(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_MODE_AF_PP, GPIO_NOPULL,
                 GPIO_SPEED_FREQ_HIGH, GPIO_AF7_USART3);

  // UART4
  GPIOInitStruct(GPIOA, GPIO_PIN_0 | GPIO_PIN_1, GPIO_MODE_AF_PP, GPIO_NOPULL,
                 GPIO_SPEED_FREQ_HIGH, GPIO_AF8_UART4);

  // UART5
  GPIOInitStruct(GPIOB, GPIO_PIN_5 | GPIO_PIN_6, GPIO_MODE_AF_PP, GPIO_NOPULL,
                 GPIO_SPEED_FREQ_HIGH, GPIO_AF14_UART5);

  // UART6
  GPIOInitStruct(GPIOG, GPIO_PIN_9 | GPIO_PIN_14, GPIO_MODE_AF_PP, GPIO_NOPULL,
                 GPIO_SPEED_FREQ_HIGH, GPIO_AF7_USART6);

  // UART7
  GPIOInitStruct(GPIOF, GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_PP, GPIO_NOPULL,
                 GPIO_SPEED_FREQ_HIGH, GPIO_AF7_UART7);

  // UART8
  GPIOInitStruct(GPIOE, GPIO_PIN_0 | GPIO_PIN_1, GPIO_MODE_AF_PP, GPIO_NOPULL,
                 GPIO_SPEED_FREQ_HIGH, GPIO_AF8_UART8);

  // SPI1
  GPIOInitStruct(GPIOA, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_PP,
                 GPIO_NOPULL, GPIO_SPEED_FREQ_LOW, GPIO_AF5_SPI1);

  // SPI2
  // GPIOInitStruct(GPIOB, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_NOPULL,
  //                GPIO_SPEED_FREQ_HIGH, GPIO_AF5_SPI2);

  // SPI4
  GPIOInitStruct(GPIOE, GPIO_PIN_2 | GPIO_PIN_5 | GPIO_PIN_6, GPIO_MODE_AF_PP,
                 GPIO_NOPULL, GPIO_SPEED_FREQ_LOW, GPIO_AF5_SPI4);

  // SPI2
  GPIOInitStruct(GPIOB, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15,
                 GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_HIGH,
                 GPIO_AF5_SPI2);

  // I2C
  GPIOInitStruct(GPIOF, GPIO_PIN_0 | GPIO_PIN_1, GPIO_MODE_AF_OD, GPIO_NOPULL,
                 GPIO_SPEED_FREQ_LOW, GPIO_AF4_I2C2);

  // LEDs
  HAL_GPIO_WritePin(LED1_GPIO_Port, LED2_Pin | LED1_Pin, GPIO_PIN_RESET);

  // IMU
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_GPIO_Pin, GPIO_PIN_SET);

  // Magnetometer
  HAL_GPIO_WritePin(MAG_GPIO_Port, MAG_LED1_Pin, GPIO_PIN_SET);

  // Power board MCUs reset
  HAL_GPIO_WritePin(SMB_RST_GPIO_Port, SMB_RST_Pin, GPIO_PIN_SET);

  // Radio
  HAL_GPIO_WritePin(RADIO_PWR_GPIO_Port, RADIO_PWR_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(FEM_GPIO_Port, FEM_CPS_Pin | FEM_CRX_Pin | FEM_CTX_Pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(RADIO_CS_GPIO_Port, RADIO_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(RADIO_RST_GPIO_Port, RADIO_RST_Pin, GPIO_PIN_SET);

  // Pattern Detection PCB (Color Sensors) -- exact pin config ported from
  // Color_sensor_bit_banging: LEDs are active-low (idle HIGH/off), I2C lines
  // are open-drain with the STM32's internal pull-up enabled.
  HAL_GPIO_WritePin(COLOR_LED_GPIO_Port,
                    COLOR_LED1_Pin | COLOR_LED2_Pin | COLOR_LED3_Pin,
                    GPIO_PIN_SET);
  HAL_GPIO_WritePin(COLOR_I2C_GPIO_Port, COLOR_I2C_SCL_Pin | COLOR_I2C_SDA_Pin,
                    GPIO_PIN_RESET);
}
