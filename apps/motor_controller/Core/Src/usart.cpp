#include "usart.h"

#include "DmaUart.h"
#include "Motor.h"

void UARTInit(void) {
  // 0. Clocks
  RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
  RCC->AHBENR |= RCC_AHBENR_GPIOAEN | RCC_AHBENR_DMA1EN;

  // 1. GPIO pin config (A14 is TX, A15 is RX)
  GPIO_InitTypeDef GPIO_InitStruct{};
  GPIO_InitStruct.Pin = USART1_TX_Pin | USART1_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF1_USART1;
  HAL_GPIO_Init(USART1_Port, &GPIO_InitStruct);

  // 2. Configure the peripheral
  USART1->CR1 = 0;
  USART1->CR2 = 0;  // 8N1 oversampling by 16, no parity, no hw flow control - all are reset values
  USART1->CR3 = 0;  // ONEBIT SAMPLE = 0, no RTS/CTS

  // 3. Baudrate: OVER16 -> BRR = f_ck / baud = 48 MHz / 2000000 = 24
  USART1->BRR = 24;

  // 4. DMA: USART1_TX, mem->periph, 8-bit, normal mode, medium priority
  DMA1_Channel2->CCR = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_PL_0;
  DMA1_Channel2->CPAR = (uint32_t)&USART1->TDR;
  DMA1->IFCR = DMA_IFCR_CGIF2;

  // 6. DMA1_CH3: USART1_RX, periph->mem, 8-bit, circular, low prio
  DMA1_Channel3->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_TCIE | DMA_CCR_TEIE;
  DMA1_Channel3->CPAR = (uint32_t)&USART1->RDR;
  DMA1_Channel3->CMAR = (uint32_t)Motor::rx_dma_buffer;
  DMA1_Channel3->CNDTR = MotorComm::msg_size;
  DMA1->IFCR = DMA_IFCR_CGIF3;
  DMA1_Channel3->CCR |= DMA_CCR_EN;

  // 7. NVIC
  NVIC_SetPriority(USART1_IRQn, 3);
  NVIC_EnableIRQ(USART1_IRQn);
  NVIC_SetPriority(DMA1_Channel2_3_IRQn, 3);
  NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);

  // 8. Enable DMA requests
  USART1->CR3 |= USART_CR3_DMAT | USART_CR3_DMAR;  // TX, RX
  USART1->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

  // 9. Use the UART library
  RegisterUartTransmitFunction(DMA_UART_Send);
}