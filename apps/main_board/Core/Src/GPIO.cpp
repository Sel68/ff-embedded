#include "Peripherals.h"

void GPIOInit() {
  GPIO_InitTypeDef GPIO_InitStruct;

  // LEDs
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = LED2_Pin | LED1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  // Switching rate using registers is 8 MHz. Using HAL is 4 MHz
  // Setting this freq didn't change stuff. It only made the oscilloscope's waveform good
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(LED1_GPIO_Port, &GPIO_InitStruct);

  // IMU
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = IMU_CS_GPIO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(IMU_CS_GPIO_Port, &GPIO_InitStruct);

  // Magnetometer
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = MAG_LED1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MAG_GPIO_Port, &GPIO_InitStruct);

  // Color Sensor LEDs
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = COLOR_LED1_Pin | COLOR_LED2_Pin | COLOR_LED3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(COLOR_LED_GPIO_Port, &GPIO_InitStruct);

  // Color Sensor bit-banged I2C
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = COLOR_I2C_SCL_Pin | COLOR_I2C_SDA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(COLOR_I2C_GPIO_Port, &GPIO_InitStruct);

  // Power board MCUs reset
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = SMB_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SMB_RST_GPIO_Port, &GPIO_InitStruct);

  // Radio
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = RADIO_CS_Pin | RADIO_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RADIO_CS_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = FEM_CPS_Pin | FEM_CRX_Pin | FEM_CTX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(FEM_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = RADIO_PWR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RADIO_PWR_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = RADIO_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(RADIO_IRQ_GPIO_Port, &GPIO_InitStruct);
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = RADIO_BUSY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(RADIO_BUSY_GPIO_Port, &GPIO_InitStruct);
  HAL_NVIC_SetPriority(EXTI4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  // UART1
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // UART2
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // UART3
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  // UART4
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF8_UART4;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // UART5
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF14_UART5;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  // UART6
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART6;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  // UART7
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_UART7;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  // UART8
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF8_UART8;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  // SPI1
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // SPI4
  GPIO_InitStruct = {};
  GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_5 | GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI4;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /************************** Initial values **********************/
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
  HAL_GPIO_WritePin(FEM_GPIO_Port, FEM_CPS_Pin | FEM_CRX_Pin | FEM_CTX_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(RADIO_CS_GPIO_Port, RADIO_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(RADIO_RST_GPIO_Port, RADIO_RST_Pin, GPIO_PIN_SET);

  // Pattern Detection PCB (Color Sensors) -- exact pin config ported from
  // Color_sensor_bit_banging: LEDs are active-low (idle HIGH/off), I2C lines
  // are open-drain with the STM32's internal pull-up enabled.
  HAL_GPIO_WritePin(COLOR_LED_GPIO_Port, COLOR_LED1_Pin | COLOR_LED2_Pin | COLOR_LED3_Pin,
                    GPIO_PIN_SET);
  HAL_GPIO_WritePin(COLOR_I2C_GPIO_Port, COLOR_I2C_SCL_Pin | COLOR_I2C_SDA_Pin, GPIO_PIN_RESET);
}
