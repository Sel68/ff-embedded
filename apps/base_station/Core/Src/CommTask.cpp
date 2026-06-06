#include <string>

#include "FreeRTOS.h"
#include "Sx1280.h"
#include "TaskManager.h"
#include "cstring"
#include "gpio.h"
#include "main.h"

#define UDP_MESSAGE_MAX_SIZE 1024

// 192.168.1.101:8080
static uint8_t host_ip[4] = {192, 168, 1, 101};
static uint16_t host_port = 8080;

#define UDP_BUFFER_SIZE 1024
static uint8_t rx_buffer[UDP_BUFFER_SIZE];

void SendUDPMessage(const std::string& message) {
  if (message.size() < UDP_MESSAGE_MAX_SIZE) {
    sendto(0, const_cast<uint8_t*>(reinterpret_cast<const uint8_t*>(message.data())),
           message.size(), host_ip, host_port);
    UART_PRINTF("[SendUDPResponse]: Sending message length: %lu\r\n", message.size());

  } else {
    UART_PRINT("[SendUDPMessage]: WARNING! Message too long.\r\n");
  }
}
void ProcessUdpMessage(const uint8_t* payload, int len) {
  UART_PRINTF("[TaskManager::CommTask]: Received through UDP message: %s\n", rx_buffer);
}

void UdpReceive() {
  int32_t received_size;
  switch (getSn_SR(0)) {
    case SOCK_UDP: {
      received_size = getSn_RX_RSR(0);
      if (received_size > 0) {
        memset(rx_buffer, 0, UDP_BUFFER_SIZE);
        received_size = recvfrom(0, rx_buffer, received_size, host_ip, &host_port);
        if (received_size > 0) {
          ProcessUdpMessage(rx_buffer, received_size);
        }
      }
      break;
    }
    case SOCK_CLOSED:
      UDPServerInit();
      break;
    default:
      UART_PRINT("[UdpReceive]: Warning! Socket not open\r\n");
      break;
  }
}

/*


*/

// Define ROLE_TX (e.g. in build flags) for the transmitting node.
// Leave it undefined for the base station / receiver.

static volatile uint8_t s_uart_rx_byte;
static char s_line_accum[29];
static volatile uint8_t s_line_len = 0;
static char s_line_ready[29];
static volatile uint8_t s_line_ready_flag = 0;

static void update_msg_from_input(char curmsg[29]) {
  if (s_line_ready_flag) {
    __disable_irq();
    strcpy(curmsg, s_line_ready);
    s_line_ready_flag = 0;
    __enable_irq();
  }
}

static inline void blink_led(void) {
  static uint32_t led_ms = 0;
  if (HAL_GetTick() - led_ms >= 250u) {
    led_ms = HAL_GetTick();
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
  }
}

void TaskManager::CommTask(void* argument) {
  UART_PRINTF("[CommTask] Start\r\n");

  bool transmission = false;

  sx1280_first_contact();
  sx1280_config_gfsk();  // MUST be byte-identical on both boards
  UART_PRINTF("[CommTask] First contact finish\r\n");

  if (transmission) {
    // ---------------- TRANSMITTER ----------------
    char curmsg[29] = "PING testingjdkdsljf";
    uint8_t seq = 0;

    while (1) {
      uint8_t tx[32];
      uint8_t rx[32];
      uint8_t n = 0;
      uint8_t rseq = 0;
      char reply[29];

      update_msg_from_input(curmsg);
      frame_build(tx, seq, curmsg);

      if (sx1280_tx_packet(tx, 32) == 0) {  // blocks until TxDone
        UART_PRINTF("[TX] sent seq=%u '%s'\r\n", seq, curmsg);
        blink_led();

        // Switch to RX immediately and wait briefly for the ACK.
        // sx1280_start_rx();
        // if (sx1280_rx_wait(rx, &n, 250) && frame_parse(rx, &rseq, reply)) {
          // UART_PRINTF("[TX] seq=%u ACK '%s' (rseq=%u %s)\r\n", seq, reply, rseq,
                      // (rseq == seq) ? "match" : "MISMATCH");
        // } else {
          // UART_PRINTF("[TX] seq=%u NO ACK (out of range?)\r\n", seq);
        // }
      } else {
        UART_PRINTF("[TX] FAILED seq=%u\r\n", seq);  // TxDone timeout / SPI issue
      }

      seq++;
      vTaskDelay(pdMS_TO_TICKS(500));  // send cadence (ticks->ms fixed)
    }

  } else {
    // ---------------- BASE STATION / RECEIVER ----------------
    sx1280_start_rx();  // arm ONCE before the loop

    while (1) {
      uint8_t rx[32];
      uint8_t tx[32];
      uint8_t n = 0;
      uint8_t crc = 0;
      uint8_t rseq = 0;
      char msg[29];

      if (sx1280_poll_rx(rx, &n, &crc) && frame_parse(rx, &rseq, msg)) {
        UART_PRINTF("[BASE] received got seq=%u '%s'\r\n", rseq, msg);
        blink_led();

        // Reply with the SAME seq so the transmitter can match it.
        // frame_build(tx, rseq, "BASE_ACK");
        // if (sx1280_tx_packet(tx, 32) != 0) {
          // UART_PRINTF("[BASE] ACK tx FAILED\r\n");
        // }

        // sx1280_start_rx();  // re-arm only AFTER consuming + replying
      }
      // tight poll; no 500 ms delay here. A 1 ms yield is plenty.
      vTaskDelay(pdMS_TO_TICKS(1));
    }
  }
}