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

void ClockInit();
void VerifyUARTComm();

uint8_t motor_id = 1;

int main(void) {
  ClockInit();
  HAL_Init();  // TODO: Swap?

  SystemTime::Init();
  LedInit();
  UARTInit();
  HallInit();
  // EncoderInit();
  PWMInit();
  // MX_ADC_Init();
  // MX_IWDG_Init(); REFRESH?
  // MX_WWDG_Init();
  // MX_TIM14_Init();
  // MX_TIM17_Init();

  // Verify UART comm between motor and main board
  VerifyUARTComm();

  motor.Init();
  // SysTick interrupts every 1ms to increment the time. We never use HAL time, so disable this
  // interrupt
  // HAL_SuspendTick();
  while (1) {
    // UART_PRINT("hey\r\n");
    motor.ControlStep();
    // SystemTime::DelayUs(200);
  }
}

void VerifyUARTComm() {
  // 0. Wait until main board reinitializes its uart. If you send too fast, it will cause
  // overrun/noise error on main board
  HAL_Delay(8000);

  // 1. Send message to main board
  UART_PRINT(MotorComm::registration_msg);

  // 2. Wait until you receive the reply
}

void ClockInit() {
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
}

void Error_Handler(void) {
  __disable_irq();
  while (1) {
  }
}