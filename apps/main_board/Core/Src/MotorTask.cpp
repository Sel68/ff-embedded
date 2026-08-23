#include "FlashBoards.h"
#include "TaskManager.h"
#include "Uart.h"
#include "usart.h"

extern bool power_board_flash_status;

void TaskManager::MotorTask(void* argument) {
  UART_PRINTF("############################# MOTOR RECEIVE TASK ############# \r\n");

  if (motor_send_task_handle) {
    // Wait until MotorSendTask finishes flashing and UART initialization.
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  }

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
  if (color_sensor_task_handle) {
    // Wait until ColorSensorTask is finished
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  }

  UART_PRINTF("############################# MOTOR SEND TASK ############# \r\n");

#if (FLASH_POWER_BOARD == 1)
  power_board_flash_status = FlashPowerBoard();  // This only flashes those boards which have the
                                                 // last bit true in their structs.
  while (!power_board_flash_status) {
    UART_PRINT("[TaskManager::MotorSendTask]: POWER BOARD NOT FLASHED\r\n");
    osDelay(pdMS_TO_TICKS(5000));
  }
  UART_PRINT(COLOR_GREEN "[TaskManager::MotorSendTask]: All boards flashed" COLOR_RESET "\r\n");
  osDelay(1);
#endif
  Usart1Init(2000000);
  Usart3Init(2000000);
  Uart4Init(2000000);
  Uart5Init(2000000);
  Uart7Init(2000000);

  // Allow MotorTask to continue.
  if (motor_task_handle) xTaskNotifyGive(motor_task_handle);
  if (comm_task_handle) xTaskNotifyGive(comm_task_handle);

  for (;;) {
    // UART_PRINT("################ MOTOR SEND TASK #############\r\n");
    // Wait until you receive new speeds

    // Send the speeds
    // Send the speeds to each motor over DMA (non-blocking)
    // int drib = 0;
    for (uint8_t i = 0; i < SystemConstants::num_motors; ++i) {
      // robot.motor.current_speed[i] = 10;
      HAL_StatusTypeDef status;

      if (i == 0) {
        memcpy(robot.motor.tx_dma_buffer[i], (uint8_t*)&robot.drib, sizeof(int));
        status = HAL_UART_Transmit_DMA(robot.motor.wheel_to_uart[i], robot.motor.tx_dma_buffer[i],
                                       sizeof(int));

        UART_PRINTF(COLOR_YELLOW "Value sent:  %d" COLOR_RESET "\r\n", robot.drib);
      } else {
        memcpy(robot.motor.tx_dma_buffer[i], (uint8_t*)&robot.motor.current_speed[i], sizeof(int));
        status = HAL_UART_Transmit_DMA(robot.motor.wheel_to_uart[i], robot.motor.tx_dma_buffer[i],
                                       sizeof(int));
      }
      if (status != HAL_OK) {
        UART_PRINTF(COLOR_RED
                    "[TaskManager::MotorSendTask]: Failed to send to motor %d" COLOR_RESET "\r\n",
                    i);
      }
      // UART_PRINTF(COLOR_GREEN "sent to motor %d. speed %d" COLOR_RESET "\r\n", i,
      // robot.motor.current_speed[i]);
    }
    osDelay(pdMS_TO_TICKS(50));
  }
}