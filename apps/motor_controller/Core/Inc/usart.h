#ifndef __USART_H__
#define __USART_H__

#include <cstdint>

static constexpr uint8_t uart_dma_tx_queue_size = 7;

struct TxJob {
  const uint8_t* data;
  uint16_t len;
};

void UARTSend(const uint8_t* data, uint16_t len);
void UARTStartDMA(const uint8_t* data, uint16_t len);
void UARTInit(void);

#endif /* __USART_H__ */
