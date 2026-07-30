#ifndef IR_SENSOR_H
#define IR_SENSOR_H

#include <cstdint>

#include "main.h"
#include "usart.h"

// Handles the dribbler IR array (STM32F031 ir_controller sub-board).
// The sub-board streams one line per sweep over UART8:
//   "IR,<v0>,<v1>,<v2>,<v3>,<v4>\r\n"
// where each v_i is (ambient_off - emitter_on) for that receiver.
class IrSensor {
 public:
  static constexpr uint8_t num_sensors = 5;
  static constexpr uint16_t rx_buffer_size = 64;

  // Flushes the UART8 fifo and arms the first DMA idle-line receive.
  // Call once, e.g. from IrTask on startup.
  void Init();

  // Call from IrTask after a UART8 RxEvent notification.
  // Parses whatever is in rx_dma_buffer and re-arms the next receive.
  void HandleRxEvent(uint16_t size);

  int16_t GetReading(uint8_t index) const;
  const int16_t* GetReadings() const { return readings; }

  // True once at least one valid line has been parsed.
  bool IsFresh() const { return fresh; }

  // DMA-accessible buffer. Reuses the same RAM region Motor.h's
  // rx_dma_buffer lives in (.motor_dma) since that's already proven
  // to be DMA/cache safe on this board.
  __attribute__((section(".motor_dma"), aligned(32))) static uint8_t rx_dma_buffer[rx_buffer_size];

 private:
  bool ParseLine(const uint8_t* data, uint16_t len);

  int16_t readings[num_sensors] = {0, 0, 0, 0, 0};
  volatile bool fresh = false;
};

#endif  // IR_SENSOR_H