#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h7xx_hal.h"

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

// PATTERN DETECTION - exact pin mapping ported from the
// Color_sensor_bit_banging test project (its LED1/LED2/LED3/I2C_SDA/I2C_SCL
// on GPIOG). Renamed with a COLOR_ prefix here only because LED1_Pin/LED2_Pin
// above are already taken by the status LEDs on GPIOE -- same ports/pins,
// just disambiguated names. This REPLACES the old COLOR_DET_LED1/2/3 pins
// (which used to sit on PG5/PG6/PG7) -- see ColorSensor.cpp for the LED
// grouping logic that goes with these exact pins.

#define COLOR_LED1_Pin GPIO_PIN_4       // was PG4 in bit-bang test -> group {0,3}
#define COLOR_LED2_Pin GPIO_PIN_3       // was PG3 in bit-bang test -> group {2,4}
#define COLOR_LED3_Pin GPIO_PIN_2       // was PG2 in bit-bang test -> channel 1
#define COLOR_LED_GPIO_Port GPIOG
#define COLOR_I2C_SCL_Pin GPIO_PIN_5
#define COLOR_I2C_SDA_Pin GPIO_PIN_6
#define COLOR_I2C_GPIO_Port GPIOG

// IMU Sensor
#define IMU_CS_GPIO_Pin GPIO_PIN_7
#define IMU_CS_GPIO_Port GPIOB

// Magnetometer Sensor
#define MAG_LED1_Pin GPIO_PIN_13
#define MAG_GPIO_Port GPIOC

// Kicker Board
// NOTE: These reflect the ACTUAL robot PCB pin routing, confirmed against
// schematic/silkscreen -- NOT the electrical team's Nucleo test rig, which
// used PA9/PA1 because that's what was available on that dev board.
#define KICK_CHG_Pin GPIO_PIN_11
#define KICK_CHG_GPIO_Port GPIOG
#define KICK_DONE_Pin GPIO_PIN_10
#define KICK_DONE_GPIO_Port GPIOG
#define KICK_DIS1_Pin GPIO_PIN_9  // TIM14_CH1
#define KICK_DIS1_GPIO_Port GPIOF
#define KICK_DIS2_Pin GPIO_PIN_8  // TIM13_CH1
#define KICK_DIS2_GPIO_Port GPIOF

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
