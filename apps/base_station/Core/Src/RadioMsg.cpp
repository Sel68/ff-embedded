
#include "TaskManager.h"

static uint8_t radio_msg_seq_id = 0;

void PrepareRadioMsg(uint8_t* msg, uint8_t msg_type, const std::string& payload) {
  // Time
  uint32_t t = GetCurrentCalibratedTimeSTM();
  msg[0] = (t >> 24) & 0xFF;
  msg[1] = (t >> 16) & 0xFF;
  msg[2] = (t >> 8) & 0xFF;
  msg[3] = (t >> 0) & 0xFF;

  // Offset
  uint32_t offset = 0;  // device_offset[device_id];
  msg[4] = (offset >> 24) & 0xFF;
  msg[5] = (offset >> 16) & 0xFF;
  msg[6] = (offset >> 8) & 0xFF;
  msg[7] = (offset >> 0) & 0xFF;

  // Type
  msg[8] = msg_type;

  std::memcpy(&msg[4], payload.data(), payload.size());

  UART_PRINTF("[PrepareRadioMsg]: T: %d\r\n", t);
}

void PrepareRadioRobotMsg(uint8_t* msg, const std::string& payload) {
  uint32_t t3 = GetCurrentTimeSTM();
  msg[0] = (t3 >> 24) & 0xFF;
  msg[1] = (t3 >> 16) & 0xFF;
  msg[2] = (t3 >> 8) & 0xFF;
  msg[3] = (t3 >> 0) & 0xFF;

  std::memcpy(&msg[4], payload.data(), payload.size());

  // UART_PRINTF("[PrepareRadioMsg]: T: %d\r\n", t_host);
}

bool SendRadioMsg(uint8_t* msg) {
  uint8_t tx[NetworkConfig::radio_msg_size];
  frame_build(tx, radio_msg_seq_id, msg);
  if (sx1280_tx_packet(tx, NetworkConfig::radio_msg_size) == 0) {
    ++radio_msg_seq_id;
    return true;
  }
  return false;
}

bool ReceiveRadioMsg(uint8_t* msg, uint32_t timeout) {
  uint8_t rx[NetworkConfig::radio_msg_size];
  uint8_t n = 0;
  uint8_t rseq = 0;
  sx1280_start_rx();
  if (sx1280_rx_wait(rx, &n, timeout) && frame_parse(rx, &rseq, msg)) return true;

  return false;
}