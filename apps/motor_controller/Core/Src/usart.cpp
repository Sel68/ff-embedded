#include "usart.h"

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
  DMA1_Channel3->CCR = DMA_CCR_MINC | DMA_CCR_CIRC;
  DMA1_Channel3->CPAR = (uint32_t)&USART1->RDR;
  DMA1_Channel3->CMAR = (uint32_t)Motor::rx_dma_buffer;
  DMA1_Channel3->CNDTR = MotorComm::msg_size;  // TODO: wrap correct? 64 or 16*4?
  DMA1->IFCR = DMA_IFCR_CGIF3;
  DMA1_Channel3->CCR |= DMA_CCR_EN;

  // 7. NVIC
  NVIC_SetPriority(USART1_IRQn, 3);
  NVIC_EnableIRQ(USART1_IRQn);
  NVIC_SetPriority(DMA1_Channel2_3_IRQn, 3);
  NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);

  // 8. Enable DMA requests
  USART1->ICR = USART_ICR_IDLECF;                  // clear stale IDLE first
  USART1->CR3 |= USART_CR3_DMAT | USART_CR3_DMAR;  // TX, RX
  USART1->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE | USART_CR1_IDLEIE;

  // 9. Use the UART library
  RegisterUartTransmitFunction(UARTSend);
}

void UARTStartDMA(const uint8_t* data, uint16_t len) {
  // HAL_UART_Transmit_DMA(&huart1, job->data, job->len);
  DMA1_Channel2->CCR &= ~DMA_CCR_EN;
  DMA1->IFCR = DMA_IFCR_CGIF2;
  DMA1_Channel2->CMAR = (uint32_t)data;
  DMA1_Channel2->CNDTR = len;
  DMA1_Channel2->CCR |= DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
}

TxJob uart_dma_tx_queue[uart_dma_tx_queue_size];
volatile uint8_t uart_dma_tx_queue_head = 0;
volatile uint8_t uart_dma_tx_busy = 0;
volatile uint8_t uart_dma_tx_queue_tail = 0;
volatile uint8_t uart_dma_tx_count = 0;

void UARTSend(const uint8_t* data, uint16_t len) {
  if (len == 0 || len > MotorComm::msg_size) return;

  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  if (!uart_dma_tx_busy) {
    uart_dma_tx_busy = 1;
    UARTStartDMA(data, len);
    __set_PRIMASK(primask);
    return;
  }

  if (uart_dma_tx_count >= uart_dma_tx_queue_size) {
    // Queue full: drop packet
    __set_PRIMASK(primask);
    return;
  }

  uart_dma_tx_queue[uart_dma_tx_queue_head].data = data;
  uart_dma_tx_queue[uart_dma_tx_queue_head].len = len;
  uart_dma_tx_queue_head += 1;
  if (uart_dma_tx_queue_head == uart_dma_tx_queue_size) {
    uart_dma_tx_queue_head = 0;
  }
  uart_dma_tx_count += 1;
  __set_PRIMASK(primask);
}