#include "TaskManager.h"
#include "Uart.h"
#include "usart.h"

void TaskManager::DefaultTask(void* argument) {
  for (;;) {
    osDelay(pdMS_TO_TICKS(1));
  }
}

#define RX_SZ 64
__attribute__((section(".motor_dma"), aligned(32))) static uint8_t rxBuf[RX_SZ];
static char asm_buf[128];
static uint16_t asm_len = 0;
static volatile uint16_t rxTail = 0;

void TaskManager::MotorTask(void* argument) {
  UART_PRINTF("[TaskManager::MotorTask]: START\r\n");

  // 1. Empty the uart fifo
  while (__HAL_UART_GET_FLAG(&huart4, UART_FLAG_RXNE)) {
    volatile uint32_t dummy = huart4.Instance->RDR;
    (void)dummy;
  }
  __HAL_UART_CLEAR_FLAG(&huart4,
                        UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
  __HAL_UART_SEND_REQ(&huart4, UART_RXDATA_FLUSH_REQUEST);

  // 2. Enable interrupts
  HAL_NVIC_SetPriority(UART4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(UART4_IRQn);

  // DMA IDLE LINE
  HAL_UARTEx_ReceiveToIdle_DMA(&huart4, rxBuf, RX_SZ);

  for (;;) {
    // DMA IDLE LINE
    if (xTaskNotifyWait(0, 0xFFFFFFFF, nullptr, portMAX_DELAY) != pdTRUE) continue;

    uint16_t head = RX_SZ - __HAL_DMA_GET_COUNTER(huart4.hdmarx);
    while (rxTail != head) {
      char c = (char)rxBuf[rxTail];
      rxTail = (rxTail + 1) % RX_SZ;
      if (c == '\n') {
        asm_buf[asm_len] = '\0';
        UART_PRINTF("[TaskManager::MotorTask]: %s\r\n", asm_buf);
        asm_len = 0;
      } else if (c != '\r' && asm_len < sizeof(asm_buf) - 1) {
        asm_buf[asm_len++] = c;
      }
    }
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
  if (huart->Instance != UART4) return;
  // circular DMA usually survives ORE; clear and notify the task to resync if needed
  __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
  BaseType_t hpw = pdFALSE;
  if (TaskManager::motor_task_handle) vTaskNotifyGiveFromISR(TaskManager::motor_task_handle, &hpw);
  portYIELD_FROM_ISR(hpw);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size) {
  if (huart->Instance != UART4) return;
  BaseType_t hpw = pdFALSE;
  if (TaskManager::motor_task_handle) vTaskNotifyGiveFromISR(TaskManager::motor_task_handle, &hpw);
  portYIELD_FROM_ISR(hpw);
  // circular DMA keeps running — no re-arm needed here
}