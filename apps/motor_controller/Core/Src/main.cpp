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

#include "Motor.h"
#include "Uart.h"
#include "adc.h"
#include "dma.h"
#include "gpio.h"
#include "iwdg.h"
#include "stm32f031x6.h"
#include "tim.h"
#include "usart.h"
#include "wwdg.h"

void ClockInit(void);

int main(void) {
  ClockInit();
  HAL_Init(); // TODO: Swap?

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
    // UART_PRINTF("Hello from motor\r\n");
    LED_GPIO_Port->ODR ^= LED_Pin;
    HAL_Delay(1000);
  }
}

void ClockInit(void) {
  // 1. Flash latency (must be set before raising SYSCLK past 24 MHz)
  // LATENCY_1 = 1 wait state, required for 24 to 48 MHz
  FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY;
  while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY);

  // 2. HSE in bypass mode (external clock)
  // HYEBYP can only be written while HSEON is clear
  RCC->CR &= ~RCC_CR_HSEON;
  while (RCC->CR & RCC_CR_HSERDY);
  RCC->CR |= RCC_CR_HSEBYP;
  RCC->CR |= RCC_CR_HSEON;
  while (!(RCC->CR & RCC_CR_HSERDY));

  // 3. LSI ON (for watchdog / RTC source)
  RCC->CSR |= RCC_CSR_LSION;
  while (!(RCC->CSR & RCC_CSR_LSIRDY));

  // 4. PLL: source = HSE, PREDIV = /1, MUL = x12
  // 4 MHz / 1 * 12 = 48 MHz
  // PLL must be off to change its config
  RCC->CR &= ~RCC_CR_PLLON;
  while (RCC->CR & RCC_CR_PLLRDY);
  RCC->CFGR2 = (RCC->CFGR2 & ~RCC_CFGR2_PREDIV) | RCC_CFGR2_PREDIV_DIV1;
  RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_PLLSRC | RCC_CFGR_PLLXTPRE | RCC_CFGR_PLLMUL)) |
              RCC_CFGR_PLLSRC_HSE_PREDIV | RCC_CFGR_PLLMUL12;
  RCC->CR |= RCC_CR_PLLON;
  while (!(RCC->CR & RCC_CR_PLLRDY));

  // 5. Bus prescalars: AHB /1, APB1 /1 -> HCLK = PCLK = 48MHz
  // Set BEFORE the switch so no bus is momentarily overlocked
  RCC->CFGR =
      (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE)) | RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE_DIV1;

  // 6. Switch SYSCLK to PLL
  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
  while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL);

  // 7. USART1 clock source = PCLK (48 MHz)
  RCC->CFGR3 = (RCC->CFGR3 & ~RCC_CFGR3_USART1SW) | RCC_CFGR3_USART1SW_PCLK;

  // 8. Keep CMSIS's cached value in sync -- HAL_Delay, HAL_RCC_GetHCLKFreq,
  //    and SysTick config all read this.
  SystemCoreClock = 48000000UL;

  // RCC_OscInitTypeDef RCC_OscInitStruct{};
  // RCC_ClkInitTypeDef RCC_ClkInitStruct{};
  // RCC_PeriphCLKInitTypeDef PeriphClkInit{};

  // /** Initializes the RCC Oscillators according to the specified parameters
  //  * in the RCC_OscInitTypeDef structure.
  //  */
  // RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI | RCC_OSCILLATORTYPE_HSE;
  // RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  // RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  // RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  // RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  // RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
  // RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  // if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
  //   Error_Handler();
  // }

  // /** Initializes the CPU, AHB and APB buses clocks
  //  */
  // RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
  // RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  // RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  // RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  // if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) {
  //   Error_Handler();
  // }
  // PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
  // PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  // if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
  //   Error_Handler();
  // }
}

void Error_Handler(void) {
  __disable_irq();
  while (1) {
  }
}