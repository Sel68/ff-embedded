#ifndef ETHERNET_K_H
#define ETHERNET_K_H

// w5500 hardware
#include "socket.h"
#include "wizchip_conf.h"

// w5500 hardware configuration
#define W5500_CS_PIN GPIO_PIN_9
#define W5500_CS_PORT GPIOA
#define W5500_RST_PIN GPIO_PIN_8
#define W5500_RST_PORT GPIOA

// LEDs
#define D3_LED_GREEN_Pin GPIO_PIN_3
#define D3_LED_GREEN_GPIO_Port GPIOB
#define D3_LED_RED_Pin GPIO_PIN_4
#define D3_LED_RED_GPIO_Port GPIOB
#define D5_LED_GREEN_Pin GPIO_PIN_5
#define D5_LED_GREEN_GPIO_Port GPIOB
#define D5_LED_RED_Pin GPIO_PIN_6
#define D5_LED_RED_GPIO_Port GPIOB

// Network configuration
extern uint8_t mac[6];
extern wiz_NetInfo net_info;
extern SPI_HandleTypeDef* w5500_hspi;

/* Function Declaration */

/* w5500 SPI functions */
// void test_basic_spi();
//  Sets SPI CS low
void cs_select(void);
// Sets SPI CS high
void cs_delect(void);
// Functions used to write data over SPI
uint8_t SPIReadWrite(uint8_t data);
void wizchip_write(uint8_t byte);
uint8_t wizchip_read(void);
void wizchip_writeburst(uint8_t* pBuf, uint16_t len);
void wizchip_readburst(uint8_t* pBuf, uint16_t len);

/* w5500 configuration */
// Entire initialization procedure (reset, registration, etc) in below order
void w5500_init(void);
// Initialize CS and RST pins
void w5500_pins_init(void);
// Sets RST pin LOW then HIGH to reset the w5500
void w5500_reset(void);
// Passes cs_select and cs_deselect to w5500 library
void w5500_register_spi(void);
// Checks cable presence
void w5500_phy_link(void);
// (For debugging) Print physical status
void w5500_phy_status(void);
// Sets IP addresses
void w5500_set_netinfo(void);

void RunLEDsIfCableOff(void);

#endif  // ETHERNET_H
