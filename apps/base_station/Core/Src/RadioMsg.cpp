#include "TaskManager.h"

static uint8_t radio_msg_seq_id = 0;

extern int32_t delta_t;
extern uint8_t device_id;
extern uint32_t current_cycle_time;
extern int32_t device_offset[SystemConstants::num_robots + 1];

void PrepareBaseStationRadioMsg(uint8_t* msg, uint8_t msg_type, uint8_t destination_id,
                                const std::string_view& payload) {
  UART_PRINTF("[PrepareBaseStationRadioMsg]: t_start = %d\r\n", GetCurrentTimeUs());
  uint8_t header_len = 13;

  // Time
  uint32_t t = GetCurrentCalibratedTimeUs();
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

  // Payload len
  int n = payload.size();

  if (n > (NetworkConfig::radio_msg_payload_size - header_len)) {
    UART_PRINTF(COLOR_RED "[PrepareBaseStationRadioMsg]: TOO BIG PAYLOAD\r\n");
    n = NetworkConfig::radio_msg_payload_size - header_len;
  }

  msg[10] = (static_cast<uint16_t>(n) >> 8) & 0xFF;
  msg[11] = static_cast<uint16_t>(n) & 0xFF;

  static uint8_t seq = 0;
  ++seq;
  msg[12] = seq;
  UART_PRINTF("sent seq %d\r\n", seq);

  std::memcpy(&msg[header_len], payload.data(), n);
  std::memset(&msg[header_len + n], 0, NetworkConfig::radio_msg_payload_size - header_len - n);

  UART_PRINTF("[PrepareBaseStationRadioMsg]: T: %d. Offset: %d\r\n", t,
              device_offset[destination_id]);
  UART_PRINTF("[PrepareBaseStationRadioMsg]: t_finis = %d\r\n", GetCurrentTimeUs());
}
uint8_t tx[NetworkConfig::radio_msg_size];

bool SendRadioMsg(uint8_t* msg) {
  uint32_t t_start = GetCurrentTimeUs();
  UART_PRINTF("[SendRadioMsg]: START tz = %d\r\n", t_start);
  frame_build(tx, radio_msg_seq_id, msg);
  bool sent = (sx1280_tx_packet(tx, NetworkConfig::radio_msg_size) == 0);

  if (!sent) {
    sx1280_port_def.sx1280_fem_off();
    return false;
  }

  // Now wait for tx done irq
  uint32_t notification;
  xTaskNotifyWait(0,           // Don't clear bits on entry
                  UINT32_MAX,  // Clear all bits on exit
                  &notification, portMAX_DELAY);

  sx1280_port_def.sx1280_fem_off();

  uint32_t t_finish = GetCurrentTimeUs();
  UART_PRINTF("[SendRadioMsg]: START tb = %d, gap = %d\r\n", t_finish, t_finish - t_start);

  if (notification & NetworkConfig::radio_tx_irq) return true;

  if (notification & NetworkConfig::radio_timeout_irq) {
    UART_PRINTF("[SendRadioMsg]: Timeout\r\n");
    return false;
  }

  UART_PRINTF(COLOR_RED "[SendRadioMsg]: BAD IRQ" COLOR_RESET "\r\n");

  return false;
}

uint32_t notification_rx;

bool ReceiveRadioMsg(uint8_t* msg, uint32_t timeout) {
  // Clear any stale notification that may have been left
  xTaskNotifyStateClear(NULL);
  ulTaskNotifyValueClear(NULL, UINT32_MAX);

  if (!sx1280_start_rx(timeout - NetworkTime::sx1280_timeout_delay)) {
    UART_PRINTF(COLOR_RED
                "\r\n\r\n\r\n[ReceiveRadioMsg]: Couldn't Start RX\r\n\r\n\r\n" COLOR_RESET "\r\n");
    osDelay(pdMS_TO_TICKS(1000));
    sx1280_clear_irq(0xFFFF);
    return false;
  }

  // use deadline_ticks instead of portMAX_DELAY.
  // portMAX_DELAY would block the task forever if the IRQ is never delivered
  
  uint32_t remaining_us = (uint32_t)((int32_t)(timeout - GetCurrentTimeUs()));
  TickType_t deadline_ticks = pdMS_TO_TICKS(remaining_us / 1000 + 2);

  if (xTaskNotifyWait(UINT32_MAX,   // Clear all stale bits on entry (belt-and-suspenders)
                      UINT32_MAX,   // Clear all bits on exit
                      &notification_rx,
                      deadline_ticks) == pdFALSE) {
    // The FreeRTOS wait itself timed out — no IRQ arrived in time.
    UART_PRINTF("[ReceiveRadioMsg]: Notification wait timed out\r\n");
    return false;
  }

  if (notification_rx & NetworkConfig::radio_rx_irq) {
    uint8_t rx[NetworkConfig::radio_msg_size];
    uint8_t n = 0;
    uint8_t rseq = 0;
    // TODO: We are first copying into rx and then msg. We can do better
    bool status = sx1280_poll_rx(rx, &n) && FrameParse(rx, &rseq, msg);
    return status;
  }

  if (notification_rx & NetworkConfig::radio_timeout_irq) {
    // UART_PRINTF("[ReceiveRadioMsg]: Timeout\r\n");
  }

  return false;
}