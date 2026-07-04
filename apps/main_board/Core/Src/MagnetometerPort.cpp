#include "MagnetometerConf.h"
#include "TaskManager.h"
#include "Uart.h"
#include "main.h"
#include "spi.h"
// #include "stm32f7xx_hal_conf.h"

// extern MagnetometerDef magnetometer_port_def;

static void magnetometer_write_cs(bool set) {
  HAL_GPIO_WritePin(MAG_GPIO_Port, MAG_LED1_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void magnetometer_spi_transmit(const uint8_t* buf, uint16_t len) {
  HAL_SPI_Transmit(&hspi4, buf, len, HAL_MAX_DELAY);
}

static void magnetometer_spi_tx_rx(const uint8_t* tx, uint8_t* rx, uint16_t len) {
  HAL_SPI_TransmitReceive(&hspi4, tx, rx, len, HAL_MAX_DELAY);
}

static void delay_ms(uint32_t t_ms) { osDelay(pdMS_TO_TICKS(t_ms)); }

MagnetometerDef magnetometer_port_def = {.magnetometer_write_cs = magnetometer_write_cs,
                                         .magnetometer_spi_tx_rx = magnetometer_spi_tx_rx,
                                         .magnetometer_spi_transmit = magnetometer_spi_transmit,
                                         .delay_ms = delay_ms};
