#include <cstring>

#include "W5500_conf.h"
#include "main.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_gpio.h"
#include "spi.h"
#include "NetworkConfig.h"

void read_burst(uint8_t *pBuf, uint16_t len) {
    HAL_SPI_Receive(&hspi1, pBuf, len, HAL_MAX_DELAY);
}

void write_burst(uint8_t *pBuf, uint16_t len) {
    HAL_SPI_Transmit(&hspi1, pBuf, len, HAL_MAX_DELAY);
}

uint8_t read_byte(void) {
    uint8_t rx;
    HAL_SPI_Receive(&hspi1, &rx, 1, HAL_MAX_DELAY);
    return rx;
}
void write_byte(uint8_t wb) {
    HAL_SPI_Transmit(&hspi1, &wb, 1, HAL_MAX_DELAY);
}

void cs_select(void) {
  // As per SPI standards, Slave or chip is selected by resetting the signal.
  HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_RESET);
}
void cs_deselect(void) {
  // As per SPI standards, Slave or chip is deselecting by setting the signal.
  HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET);
}

void write_rst_pin(int value) {
    HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, value? GPIO_PIN_SET : GPIO_PIN_RESET);
}


void msDelay(uint32_t time) {
    HAL_Delay(time);
}


// We must configure the wiznetinfo for configuring our ethernet.
// Its defined as
wiz_NetInfo wiznetInfo = {
    // Mac address
    // 00:08:DC  is the OUI — Organizationally Unique Identifier — assigned to
    // wiznet by IEEE.
    // rest we choose randomly but that much be unique.
    .mac = {0x00, 0x08, 0xDC, 0xAB, 0xCD, 0xEF},  // MCU MAC
    .ip = {NetworkConfig::base_station_ip[0], NetworkConfig::base_station_ip[1],
           NetworkConfig::base_station_ip[2], NetworkConfig::base_station_ip[3]},  // IP Of MCU
    .sn = {255, 255, 255, 0},                                                      // subnet mast
    // its just for our reference if we're usign DHCP or manually handling
    // domain names
    // other option is: NETINFO_DHCP
    .gw = {192, 168, 1, 1},
    .dhcp = NETINFO_STATIC,
    // .gw // we are not using internet so no need to setup Gateway IP Address
    // .dns // we are not using DNS as well so no need for DNS server IP
    // address.
};

W5500_def w5500_port_def  = {
    .wizNetInfo = &wiznetInfo,   

    .W5500_read_burst = read_burst,
    .W5500_write_burst = write_burst,
    .W5500_read_byte = read_byte,
    .W5500_write_byte = write_byte,


    .W5500_cs_select = cs_select,
    .W5500_cs_deselect = cs_deselect,

    .write_rst_pin = write_rst_pin,
    .msDelay = msDelay
};