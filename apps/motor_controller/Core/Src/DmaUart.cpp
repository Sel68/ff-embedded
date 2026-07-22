#include "DmaUart.h"

#include "usart.h"

static TxJob txQueue[TX_QUEUE_SIZE];
static volatile uint8_t qHead = 0;
static volatile uint8_t qTail = 0;
static volatile uint8_t txBusy = 0;

void DMA_UART_Send(const uint8_t* data, uint16_t len) {
  uint8_t nextTail = (qTail + 1) % TX_QUEUE_SIZE;

  if (nextTail == qHead) return;  // queue is full, droped

  memcpy(txQueue[qTail].data, data, len);
  txQueue[qTail].len = len;
  qTail = nextTail;

  // start DMA, if IDLE
  if (!txBusy) {
    txBusy = 1;
    TxJob* job = &txQueue[qHead];
    qHead = (qHead + 1) % TX_QUEUE_SIZE;
    HAL_UART_Transmit_DMA(&huart1, job->data, job->len);
  } else {
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart) {
  if (huart->Instance != huart1.Instance) return;

  if (qHead != qTail) {
    TxJob* job = &txQueue[qHead];
    qHead = (qHead + 1) % TX_QUEUE_SIZE;
    HAL_UART_Transmit_DMA(&huart1, job->data, job->len);
  } else {
    txBusy = 0;
  }
}