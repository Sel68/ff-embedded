#ifndef __USART_H__
#define __USART_H__

#include "main.h"

extern UART_HandleTypeDef husart1;
extern UART_HandleTypeDef husart2;
extern UART_HandleTypeDef husart3;
extern UART_HandleTypeDef huart4;
extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef husart6;
extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart8;

void Usart1Init(uint32_t baudrate);
void Usart3Init(uint32_t baudate);
void Usart2Init(void);
void Uart4Init(uint32_t baudate);
void Uart5Init(uint32_t baudate);
void Usart6Init(void);
void Uart7Init(uint32_t baudate);
void Uart8Init(void);
void UartInit();

#endif /* __USART_H__ */
