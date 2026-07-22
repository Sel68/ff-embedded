#ifndef MOTOR_COMM_H
#define MOTOR_COMM_H

#include "main.h"
#include "usart.h"

class MotorComm {
 public:
  MotorComm() {
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buf, sizeof(rx_buf));
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);  // TODO: Remove
  }

 private:
  uint8_t rx_buf[64];
};

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size) {
  
}

#endif  // MOTOR_COMM_H