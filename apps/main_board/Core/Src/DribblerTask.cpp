#include "FlashBoards.h"
#include "TaskManager.h"
#include "Uart.h"
#include "usart.h"

void TaskManager::DribblerSendTask(void* argument) {
  UART_PRINTF("############################# Dribbler SEND TASK ############# \r\n");
  for (;;) {
    memcpy(robot.dribbler.tx_dma_buffer, (uint8_t*)&robot.dribbler.dribbler_state, sizeof(int));
    HAL_StatusTypeDef status =
        HAL_UART_Transmit_DMA(&huart5, robot.dribbler.tx_dma_buffer, sizeof(int));
    if (status != HAL_OK) {
      UART_PRINTF(COLOR_RED "[TaskManager::MotorSendTask]: Failed to send to dribbler" COLOR_RESET
                            "\r\n");
    }
    UART_PRINTF(COLOR_GREEN "sent to dribbler, value: %d" COLOR_RESET "\r\n",
                robot.dribbler.dribbler_state);
    osDelay(pdMS_TO_TICKS(5));
  }
}