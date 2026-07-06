#include "RadioMsg.h"

#include "NetworkConfig.h"

static uint8_t radio_msg_seq_id = 0;

extern uint8_t device_id;
extern uint32_t robot_current_cycle_time;
extern int32_t delta_t;
extern int32_t device_offset[SystemConstants::num_robots + 1];

void PrepareRobotRadioMsg(uint8_t* msg, uint8_t msg_type, const std::string& payload) {
  int header_len = 13;

  // Time
  uint32_t t = GetCurrentTimeUs();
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

  // Destination id (0 for base station)
  msg[9] = 0;

  int n = payload.size();

  if (n > (NetworkConfig::radio_msg_payload_size - header_len)) {
    UART_PRINTF(COLOR_RED "[PrepareRobotRadioMsg]: TOO BIG PAYLOAD\r\n");
    n = NetworkConfig::radio_msg_payload_size - header_len;
  }

  msg[10] = (static_cast<uint16_t>(n) >> 8) & 0xFF;
  msg[11] = static_cast<uint16_t>(n) & 0xFF;
  msg[12] = radio_msg_seq_id;

  std::memcpy(&msg[header_len], payload.data(), n);
  std::memset(&msg[header_len + n], 0, NetworkConfig::radio_msg_payload_size - header_len - n);

  UART_PRINTF("[PrepareRobotRadioMsg]: T: %d\r\n", t);
}

bool SendRadioMsg(uint8_t* msg) {
  uint8_t tx[NetworkConfig::radio_msg_size];
  frame_build(tx, radio_msg_seq_id++, msg);

  uint32_t t_start = GetCurrentTimeUs();
  UART_PRINTF("[SendRadioMsg]: t = %d\r\n", t_start);

  bool sent = (sx1280_tx_packet(tx, NetworkConfig::radio_msg_size) == 0);

  if (!sent) {
    sx1280_port_def.sx1280_fem_off();
    return false;
  }

  UART_PRINTF("[SendRadioMsg]: Sent. t = %d\r\n", GetCurrentTimeUs());

  // Now wait for tx done irq
  uint32_t notification;
  xTaskNotifyWait(0,           // Don't clear bits on entry
                  UINT32_MAX,  // Clear all bits on exit
                  &notification, portMAX_DELAY);

  sx1280_port_def.sx1280_fem_off();

  if (notification & NetworkConfig::radio_tx_irq) return true;

  if (notification & NetworkConfig::radio_timeout_irq) {
    UART_PRINTF("[SendRadioMsg]: Timeout\r\n");
    return false;
  }

  UART_PRINTF(COLOR_RED "[SendRadioMsg]: BAD IRQ" COLOR_RESET "\r\n");

  return false;
}

bool ReceiveRadioMsg(uint8_t* msg, uint32_t timeout) {
  uint32_t t_should = NetworkTime::GetRobotResponseStartTime(robot_current_cycle_time, device_id);
  uint32_t t = GetCurrentTimeUs();
  UART_PRINTF("[ReceiveRadioMsg]: t = %d (should be t = %d). gap t = %d\r\n", t, t_should,
              t - t_should);

  if (!sx1280_start_rx(timeout)) {
    UART_PRINTF(COLOR_RED "[ReceiveRadioMsg]: Couldn't Start RX" COLOR_RESET "\r\n");
    GPIO_PinState s = HAL_GPIO_ReadPin(RADIO_BUSY_GPIO_Port, RADIO_BUSY_Pin);
    UART_PRINTF("busy peek 2: %d\r\n", (int)s);
    if (__HAL_GPIO_EXTI_GET_FLAG(RADIO_IRQ_Pin)) {
      UART_PRINTF("edge latched, ISR not running\r\n");
    }
    osDelay(pdMS_TO_TICKS(1000));
    sx1280_clear_irq(0xFFFF);
    sx1280_first_contact();  // SX_RESET pulse
    sx1280_config_gfsk();
    return false;
  }

  uint32_t notification;

  xTaskNotifyWait(0,           // Don't clear bits on entry
                  UINT32_MAX,  // Clear all bits on exit
                  &notification, portMAX_DELAY);

  if (notification & NetworkConfig::radio_rx_irq) {
    uint8_t rx[NetworkConfig::radio_msg_size];
    uint8_t n = 0;
    uint8_t rseq = 0;
    bool status = sx1280_poll_rx(rx, &n) && FrameParse(rx, &rseq, msg);
    return status;
  }

  if (notification & NetworkConfig::radio_timeout_irq) {
    // UART_PRINTF("[ReceiveRadioMsg]: Timeout\r\n");
  }

  return false;
}