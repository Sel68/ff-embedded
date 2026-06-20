#ifndef MAGNETOMETER_CONF_H
#define MAGNETOMETER_CONF_H

#include <cstdint>

struct MagnetometerDef {
  void (*magnetometer_write_cs)(bool);
  void (*magnetometer_spi_tx_rx)(const uint8_t* tx, uint8_t* rx, uint16_t len);
  void (*magnetometer_spi_transmit)(const uint8_t* buf, uint16_t len);
  void (*delay_ms)(uint32_t);
};

#endif  // MAGNETOMETER_CONF_H