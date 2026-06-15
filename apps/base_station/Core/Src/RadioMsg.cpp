#include "TaskManager.h"

static uint8_t radio_msg_seq_id = 0;

extern int32_t delta_t;
extern int32_t device_offset[SystemConstants::num_robots + 1];

void PrepareBaseStationRadioMsg(uint8_t* msg, uint8_t msg_type, uint8_t destination_id,
                                const std::string& payload) {
  // Time
  uint32_t t = GetCurrentCalibratedTimeSTM();
  msg[0] = (t >> 24) & 0xFF;
  msg[1] = (t >> 16) & 0xFF;
  msg[2] = (t >> 8) & 0xFF;
  msg[3] = (t >> 0) & 0xFF;

  // Offset
  uint32_t offset = device_offset[destination_id];  // device_offset[device_id];
  msg[4] = (offset >> 24) & 0xFF;
  msg[5] = (offset >> 16) & 0xFF;
  msg[6] = (offset >> 8) & 0xFF;
  msg[7] = (offset >> 0) & 0xFF;

  // Type
  msg[8] = msg_type;

  // Destination
  msg[9] = destination_id;

  std::memcpy(&msg[10], payload.data(), payload.size());

  UART_PRINTF("[PrepareBaseStationRadioMsg]: T: %d. Offset: %d\r\n", t,
              device_offset[destination_id]);
}

void PrepareRobotRadioMsg(uint8_t* msg, uint8_t msg_type, const std::string& payload) {
  // Time
  uint32_t t = GetCurrentTimeSTM();
  msg[0] = (t >> 24) & 0xFF;
  msg[1] = (t >> 16) & 0xFF;
  msg[2] = (t >> 8) & 0xFF;
  msg[3] = (t >> 0) & 0xFF;

  // Offset
  int32_t t2_t1 = delta_t;  // device_offset[device_id];
  msg[4] = (t2_t1 >> 24) & 0xFF;
  msg[5] = (t2_t1 >> 16) & 0xFF;
  msg[6] = (t2_t1 >> 8) & 0xFF;
  msg[7] = (t2_t1 >> 0) & 0xFF;

  // Type
  msg[8] = msg_type;

  std::memcpy(&msg[9], payload.data(), payload.size());

  UART_PRINTF("[PrepareRobotRadioMsg]: T: %d\r\n", t);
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
  uint32_t t = GetCurrentTimeSTM();
  UART_PRINTF("receive start: t %d\r\n", t);
  uint8_t rx[NetworkConfig::radio_msg_size];
  uint8_t n = 0;
  uint8_t rseq = 0;
  sx1280_start_rx();
  if (sx1280_rx_wait(rx, &n, timeout) && frame_parse(rx, &rseq, msg)) return true;
  t = GetCurrentTimeSTM();
  UART_PRINTF("receive finis: t %d\r\n", t);
  return false;
}