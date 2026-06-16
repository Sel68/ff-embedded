#include "TaskManager.h"

static uint8_t radio_msg_seq_id = 0;

extern int32_t delta_t;
extern int32_t device_offset[SystemConstants::num_robots + 1];
volatile bool sx1280_rx_irq = false;
SemaphoreHandle_t sx1280_rx_sem;
SemaphoreHandle_t sx1280_tx_sem;
volatile uint16_t irq = 0;
volatile bool is_waiting = false;

void PrepareBaseStationRadioMsg(uint8_t* msg, uint8_t msg_type, uint8_t destination_id,
                                const std::string& payload) {
  int header_len = 10;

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

  int n = payload.size();

  if (n > (NetworkConfig::radio_msg_payload_size - header_len)) {
    UART_PRINTF(COLOR_RED "[PrepareBaseStationRadioMsg]: TOO BIG PAYLOAD\r\n");
    n = NetworkConfig::radio_msg_payload_size - header_len;
  }

  // // TODO: sw crc bug
  // for (int i = header_len; i < n; ++i) {
  //   msg[i] = i;
  // }

  std::memcpy(&msg[header_len], payload.data(), n);
  std::memset(&msg[header_len + n], 0, NetworkConfig::radio_msg_payload_size - header_len - n);

  UART_PRINTF("[PrepareBaseStationRadioMsg]: T: %d. Offset: %d\r\n", t,
              device_offset[destination_id]);
}

void PrepareRobotRadioMsg(uint8_t* msg, uint8_t msg_type, const std::string& payload) {
  int header_len = 10;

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

  // Destination id (0 for base station)
  msg[9] = 0;

  int n = payload.size();

  if (n > (NetworkConfig::radio_msg_payload_size - header_len)) {
    UART_PRINTF(COLOR_RED "[PrepareRobotRadioMsg]: TOO BIG PAYLOAD\r\n");
    n = NetworkConfig::radio_msg_payload_size - header_len;
  }

  // for (int i = header_len; i < n; ++i) {
  //   msg[i] = i;
  // }

  std::memcpy(&msg[header_len], payload.data(), n);
  std::memset(&msg[header_len + n], 0, NetworkConfig::radio_msg_payload_size - header_len - n);

  UART_PRINTF("[PrepareRobotRadioMsg]: T: %d\r\n", t);
}

bool SendRadioMsg(uint8_t* msg) {
  uint8_t tx[NetworkConfig::radio_msg_size];
  frame_build(tx, radio_msg_seq_id, msg);
  xSemaphoreTake(sx1280_tx_sem, 0);  // drop any stale 'give'
  if (sx1280_tx_packet(tx, NetworkConfig::radio_msg_size) == 0) {
    // Now wait for tx done irq
    if (xSemaphoreTake(sx1280_tx_sem, pdMS_TO_TICKS(10)) != pdTRUE) {  // TODO: dynamic timeout
      UART_PRINTF("tx timeout: %d\r\n", 10);
      return false;
    } else {
      int t = GetCurrentTimeSTM();
      // UART_PRINTF("[SendRadioMsg]: getting out of sem. t = %d\r\n", t);
    }

    sx1280_port_def.sx1280_fem_off();
    ++radio_msg_seq_id;
    return true;
  }

  return false;
}

bool ReceiveRadioMsg(uint8_t* msg, uint32_t timeout) {
  uint32_t t = GetCurrentTimeSTM();
  UART_PRINTF("[ReceiveRadioMsg]: t = %d\r\n", t);
  uint8_t rx[NetworkConfig::radio_msg_size];
  uint8_t n = 0;
  uint8_t crc = 0;
  uint8_t rseq = 0;

  xSemaphoreTake(sx1280_rx_sem, 0);  // drop any stale 'give'
  is_waiting = true;
  sx1280_start_rx(timeout);

  if (xSemaphoreTake(sx1280_rx_sem, pdMS_TO_TICKS(timeout)) != pdTRUE) {
    UART_PRINTF("rx timeout: %d\r\n", timeout);
    t = GetCurrentTimeSTM();
    UART_PRINTF("[ReceiveRadioMsg]: after timeout... t = %d\r\n", t);
    is_waiting = false;
    return false;
  } else {
    t = GetCurrentTimeSTM();
    // UART_PRINTF("[ReceiveRadioMsg]: getting out of sem. t = %d\r\n", t);
  }
  is_waiting = false;

  if (sx1280_rx_irq) {
    sx1280_rx_irq = false;

    if (irq & SX1280_IRQ_RX_DONE) {
      bool sw_crc_ok = sx1280_poll_rx(rx, &n, &crc) && frame_parse(rx, &rseq, msg);
      // UART_PRINTF("sw_crc=%d type=%d dest=%d\r\n", sw_crc_ok, rx[10], rx[11]);
      return true;
    }
  }
  UART_PRINTF("rx irq value: %d\r\n", sx1280_rx_irq);
  return false;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  if (GPIO_Pin == RADIO_IRQ_Pin) {
    UART_PRINTF(COLOR_GREEN "interrupt" COLOR_RESET "\r\n");
    irq = sx1280_get_irq();

    if (irq & SX1280_IRQ_RX_TX_TIMEOUT) {
      sx1280_clear_irq(SX1280_IRQ_RX_TX_TIMEOUT);
      UART_PRINTF(COLOR_RED "interrupt: TIMEOUT. t: %d" COLOR_RESET "\r\n", GetCurrentTimeSTM());
      return;
    }

    // PROBLEM TO IDENTIFY
    if (irq & SX1280_IRQ_RX_DONE && !is_waiting) {
      UART_PRINT(COLOR_RED "RX fired but we weren't receiving. check the msg" COLOR_RESET "\r\n");
      sx1280_clear_irq(SX1280_IRQ_RX_DONE | SX1280_IRQ_CRC_ERROR);
      uint8_t rx[NetworkConfig::radio_msg_size];
      uint8_t n = 0;
      uint8_t crc = 0;
      uint8_t rseq = 0;
      uint8_t msg[NetworkConfig::radio_msg_payload_size + 1];

      bool received = sx1280_poll_rx(rx, &n, &crc);
      if (received && frame_parse(rx, &rseq, msg)) {
        UART_PRINTF(COLOR_RED "the msg type: %d and destination %d\r\n", msg[8], msg[9]);
        return;
      }
      UART_PRINTF("dddododododo\r\n");
    }

    if (!sx1280_rx_irq && is_waiting) {
      if (irq & SX1280_IRQ_RX_DONE) {
        if (irq & SX1280_IRQ_CRC_ERROR) {
          UART_PRINTF("rx has crc error\r\n");
          sx1280_clear_irq(SX1280_IRQ_CRC_ERROR);
        }
        sx1280_rx_irq = true;
        sx1280_clear_irq(SX1280_IRQ_RX_DONE);
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(sx1280_rx_sem, &woken);
        portYIELD_FROM_ISR(woken);
      }
    } else {
      sx1280_rx_irq = false;

      if (irq & SX1280_IRQ_TX_DONE) {
        UART_PRINTF("tx done: t: %d\r\n", GetCurrentTimeSTM());
        sx1280_clear_irq(SX1280_IRQ_TX_DONE);
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(sx1280_tx_sem, &woken);
        portYIELD_FROM_ISR(woken);
      }
    }
  }
}