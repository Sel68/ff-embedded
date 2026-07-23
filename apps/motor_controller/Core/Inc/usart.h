#ifndef __USART_H__
#define __USART_H__

#include <cstdint>

void UARTSend(const uint8_t* data, uint16_t len);
void UARTInit(void);

#endif /* __USART_H__ */
