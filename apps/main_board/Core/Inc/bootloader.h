#ifndef BOOTLOADER_H
#define BOOTLOADER_H


#include <stdint.h>
#include "stdbool.h"
#include "usart.h"
#include "tca9539.h"
#include "Uart.h"

// Defined in AN3155
#define BL_ACK 0x79U
#define BL_NACK 0x1FU

#define BL_UART_TIMEOUT_MS 500U // 500ms per byte — generous but not infinite


typedef enum  {BL_OKAY, BL_ERR} BL_RV;

typedef struct {
  const char* name;
  UART_HandleTypeDef* huart;
  uint8_t reset_pin;
  uint8_t boot_pin;
  const uint8_t* image;      /* firmware image flashed into this driver  */
  const unsigned int* image_len; /* its length (points at the _len constant)  */
  bool flash_this_run;    /* 1 = (re)flash now; 0 = leave it running   */
} flash_driver_def;


// static : (private functions)
// BL_RV BL_init(UART_HandleTypeDef);
// void BL_flush_rx(UART_HandleTypeDef);
// BL_RV BL_GetCommand(UART_HandleTypeDef,uint8_t *erase_cmd);
// BL_RV BL_erase(UART_HandleTypeDef);
// BL_RV BL_write_cmd(UART_HandleTypeDef,uint32_t address, uint8_t *data, uint8_t numBytes);
BL_RV BL_burn_firmware(UART_HandleTypeDef* uart, uint8_t reset_pin,uint8_t boot_pin, uint8_t* image, uint32_t* image_len);
#endif