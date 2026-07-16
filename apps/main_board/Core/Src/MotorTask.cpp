#include "TaskManager.h"
#include "Uart.h"
#include "usart.h"

#define RX_SZ 64
#define RX_MASK (RX_SZ - 1u)
#define ASM_SZ 128u

__attribute__((section(".motor_dma"), aligned(32))) static uint8_t rxBuf[RX_SZ];
static char asm_buf[128];
static uint16_t asm_len = 0;
static uint16_t rxTail = 0;

static uint32_t lastCount = 0;
static bool haveLast = false;
static uint32_t missedTotal = 0;

void SanityCheck() {
  // parse trailing integer from "I am motor N"
  uint32_t count;
  if (sscanf(asm_buf, "I am motor %lu", &count) == 1) {
    if (!haveLast) {
      haveLast = true;  // first message: just seed, no check
    } else {
      int32_t delta = (int32_t)(count - lastCount);
      if (delta == 1) {
        // perfect, in sequence
      } else if (delta > 1) {
        uint32_t missed = delta - 1;
        missedTotal += missed;
        UART_PRINTF("[Motor] MISSED %lu (jumped %lu -> %lu), total missed %lu\r\n", missed,
                    lastCount, count, missedTotal);
      } else {
        // delta <= 0: duplicate or reset/rollback
        UART_PRINTF(COLOR_RED "[Motor] OUT-OF-ORDER: %lu after %lu" COLOR_RESET "\r\n", count,
                    lastCount);
      }
    }
    lastCount = count;
  }
}

void TaskManager::MotorTask(void* argument) {
  UART_PRINTF("[TaskManager::MotorTask]: START\r\n");

  // 1. Empty the uart fifo
  while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE)) {
    volatile uint32_t dummy = huart1.Instance->RDR;
    (void)dummy;
  }
  __HAL_UART_CLEAR_FLAG(&huart1,
                        UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
  __HAL_UART_SEND_REQ(&huart1, UART_RXDATA_FLUSH_REQUEST);

  // 2. Enable interrupts
  HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART1_IRQn);

  // DMA IDLE LINE
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rxBuf, RX_SZ);

  uint32_t t_curr = GetCurrentTimeUs();
  uint32_t t_last = GetCurrentTimeUs();

  for (;;) {
    UBaseType_t wordsRemaining = uxTaskGetStackHighWaterMark(TaskManager::motor_task_handle);
    // if (wordsRemaining < 100) {
      // UART_PRINTF("Stack remaining: %lu words. t = %d\r\n", wordsRemaining, GetCurrentTimeUs());
    // }

    // DMA IDLE LINE
    if (xTaskNotifyWait(0, 0xFFFFFFFF, nullptr, portMAX_DELAY) != pdTRUE) continue;
    // t_curr = GetCurrentTimeUs();
    // UART_PRINTF("awake %d. gap %d\r\n", t_curr, t_curr - t_last);
    // t_last = t_curr;

    uint16_t head = RX_SZ - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
    while (rxTail != head) {
      char c = (char)rxBuf[rxTail];
      rxTail = (rxTail + 1u) & RX_MASK;  // rxTail = (rxTail + 1) % RX_SZ;
      if (c == '\n') {
        asm_buf[asm_len] = '\0';
        UART_PRINTF(COLOR_GREEN "[TaskManager::MotorTask]: t %d. %s" COLOR_RESET "\r\n", GetCurrentTimeMs(), asm_buf);
        SanityCheck();
        asm_len = 0;
      } else if (c != '\r' && asm_len < ASM_SZ - 1u) {
        asm_buf[asm_len++] = c;
      }
    }
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
  if (huart->Instance != USART1) return;
  // circular DMA usually survives ORE; clear and notify the task to resync if needed
  __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
  BaseType_t hpw = pdFALSE;
  if (TaskManager::motor_task_handle) vTaskNotifyGiveFromISR(TaskManager::motor_task_handle, &hpw);
  portYIELD_FROM_ISR(hpw);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size) {
  if (huart->Instance != USART1) return;
  BaseType_t hpw = pdFALSE;
  if (TaskManager::motor_task_handle) vTaskNotifyGiveFromISR(TaskManager::motor_task_handle, &hpw);
  portYIELD_FROM_ISR(hpw);
  // circular DMA keeps running — no re-arm needed here
}