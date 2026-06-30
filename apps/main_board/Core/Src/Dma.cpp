#include <stdint.h>
#include <stdbool.h>

#include "main.h"
#include "usart.h"

#define TX_RING_SIZE 1024
static uint8_t tx_ring[TX_RING_SIZE] __attribute__((section(".axi_sram"))) __attribute__((aligned(32)));
static volatile uint16_t tx_head;
static volatile uint16_t tx_tail;
static volatile uint16_t tx_dma_len;
static volatile bool tx_busy;

static void tx_kick(void) {
    if (tx_busy || tx_head == tx_tail) return;
    uint16_t len = (tx_head > tx_tail)
                 ? (tx_head - tx_tail)
                 : (TX_RING_SIZE - tx_tail);
    tx_dma_len = len;
    tx_busy    = true;

uint32_t start_addr = (uint32_t)&tx_ring[tx_tail];
uint32_t end_addr = start_addr + len;

// Align start address down to 32 bytes
uint32_t aligned_start = start_addr & ~0x1FUL;
// Align end address up to 32 bytes
uint32_t aligned_end = (end_addr + 31) & ~0x1FUL;

SCB_CleanDCache_by_Addr((uint32_t*)aligned_start, aligned_end - aligned_start);
__DSB();
    HAL_UART_Transmit_DMA(&huart6, &tx_ring[tx_tail], len);
}

void HALUartTransmitFunction(const uint8_t* data, uint16_t len) {
  HAL_UART_Transmit(&huart6, (uint8_t*)data, len, 1000);
  return;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  for (uint16_t i = 0; i < len; ++i) {
    uint16_t next = (tx_head + 1) % TX_RING_SIZE;
    if (next == tx_tail) break;
    tx_ring[tx_head] = data[i];
    tx_head = next;
  }
  tx_kick();
  if (!primask) __enable_irq();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart) {
  if (huart->Instance != USART6) return;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  tx_tail = (tx_tail + tx_dma_len) % TX_RING_SIZE;
  tx_busy = false;
  tx_kick();
  if (!primask) __enable_irq();
}