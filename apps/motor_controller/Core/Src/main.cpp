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
    TIM1  = PWM
                Input:
                Output: CH1, 2, 3 are PWM
                        CH4 puts TIM3->CNT ==> memory_encoder_value
    TIM2  = Hall
                Input:  CH1, 2, 3 are XORed into CH1 and are hall edges
                Output: ....
    TIM3  = Encoder
                Input: Encoder A and B values into channel 1 and 2
                Output: Just read CNT
    TIM14 = Speed Loop
    TIM16 = Free 1 MHz counter
    TIM17 = Nothing
*/

#include "main.h"

#include <stdio.h>
#include <string.h>

#include "Dribbler.h"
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
void VerifyUARTComm(char* registration_msg);

uint8_t motor_id = 1;
int count = 0;
bool temp = 0;

void SystemClock_Config(void);

int DribblerMain() {
  // VerifyUARTComm(registration_msg);
  hallexti_sloop_init();

  while (1) {
    // UART_PRINTF("AAA \r\n");
    static uint16_t rxTail = 0;
    if (!motor.received_command) {
      hallexti_sloop_task();
      // UART_PRINTF("BBB \r\n");
      continue;
    }
    motor.received_command = false;

    // Read the command
    uint16_t head = motor.current_size;
    while (rxTail != head) {
      if (((head - rxTail + MotorComm::msg_size) % MotorComm::msg_size) >= (int)sizeof(int32_t)) {
        int32_t value;
        memcpy(&value, &motor.rx_dma_buffer[rxTail], sizeof(value));
        rxTail = (rxTail + sizeof(value)) & (MotorComm::msg_size - 1);
        if (value > 0 && temp) {
          count = 0;
          UART_PRINTF("DDD\r\n");
          UART_PRINTF("Dribbler ON\r\n");
          hallexti_sloop_start();
          temp = 0;
          UART_PRINTF("FFF, temp: %d\r\n", temp);
        } else if (value == 0 && !temp) {
          count++;
          UART_PRINTF("Dribbler OFF\r\n");
          if(count >= 5){
            hallexti_sloop_stop();
            temp = 1;
            UART_PRINTF("FFF, temp: %d\r\n", temp);
          }
        }
      } else {
        break;
      }
    }

    hallexti_sloop_task();
  }
}

int DriverMotorMain() {
  SystemTime::Init();
  HallInit();
  // EncoderInit();
  PWMInit();
  // MX_ADC_Init();
  // MX_IWDG_Init(); REFRESH?
  // MX_WWDG_Init();
  // MX_TIM14_Init();
  // MX_TIM17_Init();

  // Verify UART comm between motor and main board
  char registration_msg[] = "I am motor";
  VerifyUARTComm(registration_msg);

  // SysTick interrupts every 1ms to increment the time. We never use HAL time, so disable this
  // interrupt
  // HAL_SuspendTick();
  motor.Init();

  while (1) {
    motor.ControlStep();
  }
}

int main(void) {
  // Clock must come first, then HAL
  ClockInit();
  HAL_Init();
  LedInit();
  UARTInit();

#if Dribbler
  DribblerMain();
#else
  DriverMotorMain();
#endif
}

void VerifyUARTComm(char* registration_msg) {
  // 0. Wait until main board reinitializes its uart. If you send too fast, it will cause
  // overrun/noise error on main board
  HAL_Delay(8000);

  // 1. Send message to main board
  UART_PRINTF("%s\r\n", registration_msg);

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

#if Dribbler

void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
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

  /** Enables the Clock Security System
   */
  HAL_RCC_EnableCSS();
}

#else

#endif