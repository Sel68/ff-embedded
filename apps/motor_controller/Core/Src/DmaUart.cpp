#include "DmaUart.h"

#include "MotorConfig.h"
#include "usart.h"

static TxJob txQueue[TX_QUEUE_SIZE];
volatile uint8_t qHead = 0;
volatile uint8_t qTail = 0;
volatile uint8_t txBusy = 0;

void TxStartNext() {
  TxJob* job = &txQueue[qHead];
  qHead = (qHead + 1) % TX_QUEUE_SIZE;

  // HAL_UART_Transmit_DMA(&huart1, job->data, job->len);
  DMA1_Channel2->CCR &= ~DMA_CCR_EN;
  DMA1->IFCR = DMA_IFCR_CGIF2;
  DMA1_Channel2->CMAR = (uint32_t)job->data;
  DMA1_Channel2->CNDTR = job->len;
  DMA1_Channel2->CCR |= DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
}

void DMA_UART_Send(const uint8_t* data, uint16_t len) {
  if (len > MotorComm::msg_size) len = MotorComm::msg_size;

  uint8_t nextTail = (qTail + 1) % TX_QUEUE_SIZE;
  if (nextTail == qHead) return;  // queue is full, droped

  memcpy(txQueue[qTail].data, data, len);
  txQueue[qTail].len = len;

  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  qTail = nextTail;
  if (!txBusy) {
    txBusy = 1;
    TxStartNext();
  }
  __set_PRIMASK(primask);
}