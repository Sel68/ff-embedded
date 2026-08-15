#include "FlashBoards.h"
#include "FlashBoards.h"
#include "TaskManager.h"
#include "Uart.h"
#include "usart.h"

extern bool power_board_flash_status;

void TaskManager::MotorTask(void* argument) {
  UART_PRINTF("############################# MOTOR RECEIVE TASK ############# \r\n");

  // Wait until MotorSendTask finishes flashing and UART initialization.
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  UART_PRINTF("############################# MOTOR RECEIVE TASK ############# \r\n");

  // Wait until MotorSendTask finishes flashing and UART initialization.
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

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

#if (FLASH_POWER_BOARD == 1)
  power_board_flash_status = FlashPowerBoard();  // This only flashes those boards which have the
                                                 // last bit true in their structs.
  while (!power_board_flash_status) {
    UART_PRINT("[TaskManager::MotorSendTask]: POWER BOARD NOT FLASHED\r\n");
    osDelay(pdMS_TO_TICKS(5000));
  }
#endif
  MX_UART4_Init(2000000);
  MX_USART1_UART_Init(2000000);
  MX_USART3_UART_Init(2000000);
  MX_UART5_Init(2000000);
  MX_UART7_Init(2000000);

  // Allow MotorTask to continue.
  xTaskNotifyGive(TaskManager::motor_task_handle);

  uint8_t i = 0;
  int ctr = 0;
  for (;;) {
    // UART_PRINTF("############################# MOTOR SEND TASK ############# %d\r\n", ++ctr);
    // Wait until you receive new speeds

    // Send the speeds
    // Send the speeds to each motor over DMA (non-blocking)
    for (i = 0; i < SystemConstants::num_motors; ++i) {
      memcpy(robot.motor.tx_dma_buffer[i], (uint8_t*)&robot.motor.current_speed[i], sizeof(int));
      HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(robot.motor.wheel_to_uart[i],
                                                       robot.motor.tx_dma_buffer[i], sizeof(int));
      if (status != HAL_OK) {
        UART_PRINTF(COLOR_RED
                    "[TaskManager::MotorSendTask]: Failed to send to motor %d" COLOR_RESET "\r\n",
                    i);
      }
      // UART_PRINTF(COLOR_GREEN "sent to motor %d. speed %d" COLOR_RESET "\r\n", i, robot.motor.current_speed[i]);
    }
    robot.motor.current_speed[i] = 0;
    // Yield to same-priority tasks (CommTask, etc.) before waiting
    osDelay(pdMS_TO_TICKS(10));
  }
}