#ifndef Dribbler_MOTORS_H
#define Dribbler_MOTORS_H

#include <cstdint>

#include "MotorConfig.h"
#include "SystemConstants.h"
#include "usart.h"

class Dribbler {
 public:
  __attribute__((section(".dribbler_dma"),
                 aligned(32))) static uint8_t tx_dma_buffer[MotorComm::msg_size];

  void init();
  void setState(int val);

  int dribbler_state = 0;
};

#endif