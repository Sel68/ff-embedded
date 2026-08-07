// #include "IrSensor.h"

// #include <cstdio>
// #include <cstring>

// __attribute__((section(".ir_dma"),
//                aligned(32))) uint8_t IrSensor::rx_dma_buffer[IrSensor::rx_buffer_size];

// void IrSensor::Init() {
//   // Same "empty fifo + clear error flags" sequence MotorTask uses before
//   // arming DMA, so we don't start mid-line if the board was already
//   // streaming before we got here.
//   while (__HAL_UART_GET_FLAG(&huart8, UART_FLAG_RXNE)) {
//     volatile uint32_t dummy = huart8.Instance->RDR;
//     (void)dummy;
//   }
//   __HAL_UART_CLEAR_FLAG(&huart8,
//                         UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
//   __HAL_UART_SEND_REQ(&huart8, UART_RXDATA_FLUSH_REQUEST);

//   HAL_UARTEx_ReceiveToIdle_DMA(&huart8, rx_dma_buffer, rx_buffer_size);
// }

// void IrSensor::HandleRxEvent(uint16_t size) {
//   ParseLine(rx_dma_buffer, size);

//   // Re-arm for the next line. Idle-line DMA is one-shot per call, so this
//   // has to happen every time or the sub-board's next line is dropped.
//   HAL_UARTEx_ReceiveToIdle_DMA(&huart8, rx_dma_buffer, rx_buffer_size);
// }

// bool IrSensor::ParseLine(const uint8_t* data, uint16_t len) {
//   // Sanity check before touching sscanf - cheap and catches torn/garbage
//   // lines (e.g. we caught it mid-transmission after a reset).
//   if (len < 8 || len >= rx_buffer_size || data[0] != 'I' || data[1] != 'R' || data[2] != ',') {
//     return false;
//   }

//   char line[rx_buffer_size + 1];
//   memcpy(line, data, len);
//   line[len] = '\0';

//   int v[num_sensors];
//   int parsed = sscanf(line, "IR,%d,%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3], &v[4]);
//   if (parsed != num_sensors) return false;

//   for (uint8_t i = 0; i < num_sensors; i++) {
//     readings[i] = (int16_t)v[i];
//   }
//   fresh = true;
//   return true;
// }

// int16_t IrSensor::GetReading(uint8_t index) const {
//   if (index >= num_sensors) return 0;
//   return readings[index];
// }


#include "IrSensor.h"

#include <charconv>

__attribute__((section(".ir_dma"),
               aligned(32))) uint8_t IrSensor::rx_dma_buffer[IrSensor::rx_buffer_size];

void IrSensor::Init() {
  // Same "empty fifo + clear error flags" sequence MotorTask uses before
  // arming DMA, so we don't start mid-line if the board was already
  // streaming before we got here.
  while (__HAL_UART_GET_FLAG(&huart8, UART_FLAG_RXNE)) {
    volatile uint32_t dummy = huart8.Instance->RDR;
    (void)dummy;
  }
  __HAL_UART_CLEAR_FLAG(&huart8,
                        UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
  __HAL_UART_SEND_REQ(&huart8, UART_RXDATA_FLUSH_REQUEST);

  HAL_UARTEx_ReceiveToIdle_DMA(&huart8, rx_dma_buffer, rx_buffer_size);
}

void IrSensor::HandleRxEvent(uint16_t size) {
  ParseLine(rx_dma_buffer, size);

  // Re-arm for the next line. Idle-line DMA is one-shot per call, so this
  // has to happen every time or the sub-board's next line is dropped.
  HAL_UARTEx_ReceiveToIdle_DMA(&huart8, rx_dma_buffer, rx_buffer_size);
}

bool IrSensor::ParseLine(const uint8_t* data, uint16_t len) {
  // Sanity check up front - cheap and catches torn/garbage lines
  // (e.g. we caught it mid-transmission after a reset).
  if (len < 8 || len >= rx_buffer_size || data[0] != 'I' || data[1] != 'R' || data[2] != ',') {
    return false;
  }

  // std::from_chars instead of sscanf: no format-string engine, no
  // exceptions (reports errors via a return code we check below), no
  // intermediate null-terminated copy needed, and much lighter on
  // stack - it parses straight out of the DMA buffer.
  const char* p = reinterpret_cast<const char*>(data) + 3;  // skip "IR,"
  const char* end = reinterpret_cast<const char*>(data) + len;

  int16_t parsed[num_sensors];
  for (uint8_t i = 0; i < num_sensors; i++) {
    auto result = std::from_chars(p, end, parsed[i]);
    if (result.ec != std::errc()) return false;  // malformed number - discard this line
    p = result.ptr;

    if (i < num_sensors - 1) {
      if (p >= end || *p != ',') return false;  // missing separator - discard this line
      ++p;
    }
  }

  for (uint8_t i = 0; i < num_sensors; i++) {
    readings[i] = parsed[i];
  }
  fresh = true;
  return true;
}

int16_t IrSensor::GetReading(uint8_t index) const {
  if (index >= num_sensors) return 0;
  return readings[index];
}