#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f0xx_hal.h"

void Error_Handler(void);
void Init();
void ClockInit();
void VerifyUARTComm();

/********************** GPIO A ***********************/
// A0
#define HallA_Pin GPIO_PIN_0
#define HallA_GPIO_Port GPIOA
// A1
#define HallB_Pin GPIO_PIN_1
#define HallB_GPIO_Port GPIOA
// A2
#define HallC_Pin GPIO_PIN_2
#define HallC_GPIO_Port GPIOA
// A3
#define M1_VOL_Pin GPIO_PIN_3
#define M1_VOL_GPIO_Port GPIOA
// A4
#define M1_CURR_Pin GPIO_PIN_4
#define M1_CURR_GPIO_Port GPIOA
// TODO: A5
// A6, A7
#define Encoder_A_Pin GPIO_PIN_6
#define Encoder_B_Pin GPIO_PIN_7
#define Encoder_Port GPIOA
// A8, A9, A10
#define TIM1_CH1_Pin GPIO_PIN_8
#define TIM1_CH2_Pin GPIO_PIN_9
#define TIM1_CH3_Pin GPIO_PIN_10
// #define TIM1_CH4_Pin GPIO_PIN_11
#define TIM1_CHx_Port GPIOA
// A11
#define OC_SEL_Pin GPIO_PIN_11
#define OC_SEL_GPIO_Port GPIOA
// TODO: A12, A13
// A14, A15
#define USART1_RX_Pin GPIO_PIN_14
#define USART1_TX_Pin GPIO_PIN_15
#define USART1_Port GPIOA

/********************** GPIO B ***********************/
// B7
#define LED_Pin GPIO_PIN_7
#define LED_GPIO_Port GPIOB
// B12, B13, B14, B15
#define TIM1_BKIN_Pin GPIO_PIN_12
#define TIM1_CH1N_Pin GPIO_PIN_13
#define TIM1_CH2N_Pin GPIO_PIN_14
#define TIM1_CH3N_Pin GPIO_PIN_15
#define TIM1_CHxN_Port GPIOB

/********************** GPIO F ***********************/
// F6
#define STBY_2_Pin GPIO_PIN_6
#define STBY_2_GPIO_Port GPIOF
// F7
#define STBY_1_Pin GPIO_PIN_7
#define STBY_1_GPIO_Port GPIOF

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
