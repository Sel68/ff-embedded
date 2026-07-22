#include "TaskManager.h"
#include "Uart.h"
#include "usart.h"

void TaskManager::MotorTask(void* argument) {
  UART_PRINTF("[TaskManager::MotorTask]: START\r\n");

  for (uint8_t i = 0; i < SystemConstants::num_motors; ++i) {
    // 1. Empty the uart fifo
    while (__HAL_UART_GET_FLAG(robot.motor.wheel_to_uart[i], UART_FLAG_RXNE)) {
      volatile uint32_t dummy = robot.motor.wheel_to_uart[i]->Instance->RDR;
      (void)dummy;
    }
    __HAL_UART_CLEAR_FLAG(robot.motor.wheel_to_uart[i],
                          UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
    __HAL_UART_SEND_REQ(robot.motor.wheel_to_uart[i], UART_RXDATA_FLUSH_REQUEST);

    // 2. Enable interrupts
    HAL_NVIC_SetPriority(robot.motor.wheel_uart_irq[i], 5, 0);
    HAL_NVIC_EnableIRQ(robot.motor.wheel_uart_irq[i]);

    // DMA IDLE LINE
    HAL_UARTEx_ReceiveToIdle_DMA(robot.motor.wheel_to_uart[i], robot.motor.rx_dma_buffer[i],
                                 MotorComm::msg_size);
  }

  for (;;) {
    // UBaseType_t wordsRemaining = uxTaskGetStackHighWaterMark(TaskManager::motor_task_handle);
    // if (wordsRemaining < 100) {
    // UART_PRINTF("Stack remaining: %lu words. t = %d\r\n", wordsRemaining, GetCurrentTimeUs());
    // }

    // DMA IDLE LINE
    uint32_t notified = 0;
    if (xTaskNotifyWait(0, 0xFFFFFFFF, &notified, portMAX_DELAY) != pdTRUE) continue;

    for (int w = 0; w < SystemConstants::num_motors; ++w) {
      if (notified & (1u << w)) {
        robot.motor.ReceiveMotorResponse(w);
      }
    }
  }
}

void TaskManager::MotorSendTask(void* argument) {
  UART_PRINTF("############################# MOTOR SEND TASK ############# \r\n");
  uint8_t i = 0;
  for (;;) {
    UART_PRINTF("############################# MOTOR SEND TASK ############# \r\n");
    // Wait until you receive new speeds

    // Send the speeds
    for (i = 0; i < SystemConstants::num_motors; ++i) {
      memcpy(robot.motor.tx_dma_buffer[i], (uint8_t*)&robot.motor.current_speed[i], sizeof(int));
      HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(robot.motor.wheel_to_uart[i],
                                                       robot.motor.tx_dma_buffer[i], sizeof(int));
      if (status != HAL_OK) {
        UART_PRINT(COLOR_RED "[TaskManager::MotorSendTask]: Failed to send to motor" COLOR_RESET
                             "\r\n");
      }
      UART_PRINTF(COLOR_GREEN "sent to motor %d" COLOR_RESET "\r\n", i);
    }

    osDelay(pdMS_TO_TICKS(500));
  }
}