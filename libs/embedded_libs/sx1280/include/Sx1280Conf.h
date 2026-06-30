#ifndef SX1280_CONF_H
#define SX1280_CONF_H

#include <cstdint>

struct Sx1280Def {
  void (*sx1280_write_pwr)(bool);
  void (*sx1280_write_rst)(bool);
  void (*sx1280_write_cs)(bool);
  bool (*sx1280_read_busy)(void);
  void (*sx1280_transmit_receive)(const uint8_t* tx, uint8_t* rx, uint16_t len);
  uint32_t (*hal_get_tick)();
  int (*sx1280_wait_busy)(uint32_t);
  void (*fem_write_cps)(bool set);
  void (*fem_write_crx)(bool set);
  void (*fem_write_ctx)(bool set);
  void (*fem_write_ant)(bool set);
  void (*sx1280_fem_off)(void); 
  void (*sx1280_fem_rx)(void);
  void (*sx1280_fem_tx)(void);
  void (*delay_ms)(int);
};

#endif  // SX1280_CONF_H