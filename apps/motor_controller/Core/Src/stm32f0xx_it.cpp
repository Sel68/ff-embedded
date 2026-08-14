#include "stm32f0xx_it.h"

#include "Motor.h"
#include "MotorConfig.h"
#include "adc.h"
#include "dma.h"
#include "gpio.h"
#include "main.h"

extern volatile uint8_t uart_dma_tx_busy;

extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim14;

extern WWDG_HandleTypeDef hwwdg;

void NMI_Handler(void) {
  while (1) {
  }
}

void HardFault_Handler(void) {
  while (1) {
  }
}

void SVC_Handler(void) {}
void PendSV_Handler(void) {}
void SysTick_Handler(void) { uwTick += uwTickFreq; }
void WWDG_IRQHandler(void) { HAL_WWDG_IRQHandler(&hwwdg); }

#if !Dribbler

extern volatile uint8_t uart_dma_tx_count;
extern volatile uint8_t uart_dma_tx_busy;
extern volatile uint8_t uart_dma_tx_queue_tail;
extern TxJob uart_dma_tx_queue[uart_dma_tx_queue_size];

void DMA1_Channel2_3_IRQHandler(void) {
  if (DMA1->ISR & (DMA_ISR_TCIF2 | DMA_ISR_TEIF2)) {
    DMA1->IFCR = DMA_IFCR_CGIF2;        // clear global interrupt flag
    DMA1_Channel2->CCR &= ~DMA_CCR_EN;  // disable

    if (uart_dma_tx_count == 0) {
      uart_dma_tx_busy = 0;
      return;
    }

    TxJob& job = uart_dma_tx_queue[uart_dma_tx_queue_tail];
    uart_dma_tx_queue_tail += 1;
    if (uart_dma_tx_queue_tail == uart_dma_tx_queue_size) uart_dma_tx_queue_tail = 0;
    uart_dma_tx_count -= 1;
    UARTStartDMA(job.data, job.len);
  }
}

static volatile uint16_t rx_read_pos = 0;

static inline uint16_t RxWritePos() {
  return MotorComm::msg_size - (uint16_t)DMA1_Channel3->CNDTR;
}

void USART1_IRQHandler(void) {
  uint32_t isr = USART1->ISR;

  if (isr & USART_ISR_IDLE) {  // set when rx line stays high for one full frame (5us at 2mbps)
    USART1->ICR = USART_ICR_IDLECF;  // clear

    uint16_t write_pos = RxWritePos();

    if (write_pos != rx_read_pos) {
      motor.current_size = write_pos;
      // (write_pos >= rx_read_pos)
      //                          ? (write_pos - rx_read_pos)
      //                          : (MotorComm::msg_size - rx_read_pos + write_pos);
      motor.received_command = true;
      rx_read_pos = write_pos;
    }
  }

  // clear error flags if any
  if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
    USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF | USART_ICR_PECF;
  }
}

void TIM1_CC_IRQHandler(void) {}

void TIM3_IRQHandler(void) {}

void TIM14_IRQHandler(void) { HAL_TIM_IRQHandler(&htim14); }

void (*pNextAdcFunc)();

static void tempMeasurementDone() {
  // uint16_t temperature = ADC1->DR;

  ADC1->CHSELR = ADC_CHSELR_CHSEL4;  // channel 4 (motor current)
  ADC1->SMPR = 0;                    // 1.5 ADC clock cycles sampling time
  ADC1->CFGR1 =
      ADC_CFGR1_OVRMOD | ADC_CFGR1_DMAEN | ADC_CFGR1_EXTSEL_0 | ADC_CFGR1_EXTEN_0 | ADC_CFGR1_CONT;
  ADC1->IER = 0;
  ADC1->CR |= ADC_CR_ADSTART;
}

static void voltageMeasurementDone() {
  // uint16_t volts = ADC1->DR;

  ADC1->CHSELR = ADC_CHSELR_CHSEL16;             // temperature sensor
  ADC1->SMPR = ADC_SMPR_SMP_2 | ADC_SMPR_SMP_1;  // 71.5 clock cycles sampling time
  ADC1->CFGR1 = ADC_CFGR1_OVRMOD;
  ADC1->CR |= ADC_CR_ADSTART;

  pNextAdcFunc = &tempMeasurementDone;
}

void DMA1_Channel1_IRQHandler(void) {
  // HAL_DMA_IRQHandler(&hdma_adc1);
  // clear flags
  // Writing 1 clears the flags
  DMA1->IFCR = DMA_IFCR_CGIF1;  // DMA Interrupt Flag Clear Register => Write Clear Global
                                // Interrupt Flag Channel 1

  // ADC Interrupt Status Register = clear flags => End of sampling flag, end of conversion flag,
  // end of sequence flag, overrun error flag
  ADC1->ISR = ADC_ISR_EOSMP | ADC_ISR_EOC | ADC_ISR_EOSEQ | ADC_ISR_OVR;

  // configure for voltage measurement
  // ADC Channel Selection Register. Set Channel 3 as active conversion channel
  ADC1->CHSELR = ADC_CHSELR_CHSEL3;  // bus voltage

  // ADC Configuration Register = Overrun Mode. Configures the ADC Data register (DR) to override
  // old conversion values with new ones if a new sample finishes before previous is read. Prevents
  // ADC from locking up on overrun error during quick continous sampling
  ADC1->CFGR1 =
      ADC_CFGR1_OVRMOD;  // It disabled DMA, sets single conversion mode. Overwrite enabled

  // ADC interrupt enable register = Enable the END OF SEQUENCE INTERRUPT. ADC will generate
  // ADC1_IRQHandler when single voltage sample is here, i.e, when the conversion Channel 3
  // compelete.
  ADC1->IER = ADC_IER_EOSEQIE;

  // ADC Control Register. Start ADC Conversion (keep existing control states like ADC Enable)
  ADC1->CR |= ADC_CR_ADSTART;

  pNextAdcFunc = &voltageMeasurementDone;

  // doControl();
}

void ADC1_IRQHandler(void) {
  // clear flags
  ADC1->ISR = ADC_ISR_EOSMP | ADC_ISR_EOC | ADC_ISR_EOSEQ | ADC_ISR_OVR;

  pNextAdcFunc();
}

void TIM1_BRK_UP_TRG_COM_IRQHandler(void) {
  uint32_t sr = TIM1->SR;

  if (sr & TIM_SR_BIF) {
    TIM1->SR = ~TIM_SR_BIF;
    // Hardware has already cleared MOE. Just record it
    motor.motor_state = MotorState::FAULT;
    motor.fault_type = MotorFault::BREAK_PIN_PULLED_ACTIVE;
  }

  if (sr & TIM_SR_UIF) {
    TIM1->SR = ~TIM_SR_UIF;
    // TODO: Control
  }
}

#endif