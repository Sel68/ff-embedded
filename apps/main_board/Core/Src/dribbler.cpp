#include "dribbler.h"

__attribute__((section(".dribbler_dma"),
               aligned(32))) uint8_t Dribbler::tx_dma_buffer[MotorComm::msg_size];

void Dribbler::init() {}

void Dribbler::setState(int val) { this->dribbler_state = val; }
