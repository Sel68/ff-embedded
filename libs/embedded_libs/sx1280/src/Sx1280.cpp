
#include "Sx1280.h"

#include <stdio.h>
#include <string.h>

#include "NetworkConfig.h"
#include "Sx1280Conf.h"
#include "SystemConstants.h"
#include "Timing.h"
#include "Uart.h"

extern Sx1280Def sx1280_port_def;

int sx1280_first_contact(void) {
  uint8_t tx[2];
  uint8_t rx[2] = {0};

  /* FEM: select ANT1 (FEM_ANTSEL low) and keep the FEM off (CPS/CRX/CTX low)
   * for first contact — we are not transmitting or receiving yet. */
  sx1280_port_def.fem_write_ant(0);
  sx1280_port_def.sx1280_fem_off();

  /* 1. Power the radio rail (RADIO_PWR active-high) and let it settle. */
  sx1280_port_def.sx1280_write_pwr(1);
  UART_PRINTF("[Sx1280FirstContact]: Power ON\r\n");
  sx1280_port_def.delay_ms(100);

  /* 2. Reset pulse (SX_RESET active-low). */
  sx1280_port_def.sx1280_write_rst(0);
  sx1280_port_def.delay_ms(100);
  sx1280_port_def.sx1280_write_rst(1);
  UART_PRINTF("[Sx1280FirstContact]: Reset Finish\r\n");

  /* 3. Wait for the chip to come out of reset (BUSY low). */
  if (sx1280_port_def.sx1280_wait_busy(10) != 0) {
    UART_PRINTF(COLOR_RED
                "[Sx1280FirstContact]: ERROR - BUSY stuck high, chip not responding" COLOR_RESET
                "\r\n");
    return -1;
  }
  UART_PRINTF("[Sx1280FirstContact]: Chip is ready\r\n");

  /* 4. SetStandby(STDBY_RC). */
  tx[0] = SX1280_CMD_SET_STANDBY;
  tx[1] = SX1280_STDBY_RC;
  sx1280_xfer(tx, rx, 2);
  UART_PRINTF("[Sx1280FirstContact]: Set the chip on standby. RESPONSE: 0x%02X 0x%02X\r\n", rx[0],
              rx[1]);

  /* 5. Let SetStandby complete. */
  if (sx1280_port_def.sx1280_wait_busy(10) != 0) {
    UART_PRINTF(COLOR_RED
                "[Sx1280FirstContact]: ERROR - BUSY stuck high while waiting for completion of "
                "standby." COLOR_RESET "\r\n");
    return -1;
  }

  /* 6. GetStatus. */
  tx[0] = SX1280_CMD_GET_STATUS;
  tx[1] = 0x00;
  sx1280_xfer(tx, rx, 2);
  UART_PRINTF("[Sx1280FirstContact]: Chip Status Response = 0x%02X 0x%02X\r\n", rx[0], rx[1]);

  /* 7. Decode each returned byte's status fields. */
  for (int i = 0; i < 2; i++) {
    uint8_t b = rx[i];
    uint8_t circuit_mode = (b >> 5) & 0x7;
    uint8_t cmd_status = (b >> 2) & 0x7;
    UART_PRINTF("[Sx1280FirstContact]: Status Details: Byte 0x%02X -> mode 0x%X, cmd 0x%X\r\n", b,
                circuit_mode, cmd_status);
    if (circuit_mode == 0x2) {
      UART_PRINTF("[Sx1280FirstContact]: MODE = STDBY_RC - alive!)\r\n");
    }
  }

  return 0;
}

int sx1280_tx_packet(const uint8_t* payload, uint8_t len) {
  uint8_t tx[2 + NetworkConfig::radio_msg_size];
  uint8_t rx[2 + NetworkConfig::radio_msg_size];
  uint8_t p[3];

  if (sx1280_port_def.sx1280_wait_busy(2) != 0) {
    if (!sx1280_set_standby()) {
      UART_PRINTF(COLOR_RED "[sx1280_tx_packet]: wait busy" COLOR_RESET "\r\n");
      sx1280_port_def.sx1280_fem_off();
      return -1;
    }
  }

  sx1280_clear_irq(0xFFFF);

  /* WriteBuffer at offset 0. */
  tx[0] = SX1280_CMD_WRITE_BUFFER;
  tx[1] = 0x00;
  for (uint8_t i = 0; i < len; i++) {
    tx[2 + i] = payload[i];
  }
  sx1280_xfer(tx, rx, (uint16_t)(2 + len));

  sx1280_port_def.sx1280_fem_tx();

  // TODO: MICROSECONDS
  /* SetTx: timeout = PERIOD_1MS * 0x0064 = 100 ms. */
  p[0] = SX1280_PERIOD_1MS;
  p[1] = 0x00;
  p[2] = 0x04;  // TODO: IMPORTANT. I've set this to 4ms

  if (sx1280_cmd(SX1280_CMD_SET_TX, p, 3)) return 0;
  sx1280_port_def.sx1280_fem_off();

  return -1;
}

bool sx1280_start_rx(uint32_t timeout_us) {
  uint8_t p[3];
  if (sx1280_port_def.sx1280_wait_busy(2) == -1) {
    if (!sx1280_set_standby()) {
      UART_PRINTF(COLOR_RED "[sx1280_start_rx]: wait busy" COLOR_RESET "\r\n");
      sx1280_port_def.sx1280_fem_off();
      return false;
    }
  }

  sx1280_clear_irq(0xFFFF);
  sx1280_port_def.sx1280_fem_rx();

  // TIMEOUT CALCULATION
  // IMPORTANT NOTE: timeout is not the duration, it is the fixed final global time.
  // For example, timeout 50 does NOT mean it will exit after 50us. If the current time is 30, then
  // we will timeout after 20us. Similarly, if the current time is 40, we will timeout in just
  // 10us.
  uint32_t t_curr = GetCurrentTimeUs();
  int32_t remaining_us = (int32_t)(timeout_us - t_curr);

  if (remaining_us <= 0) {
    UART_PRINTF("[Sx1280StartRx]: Can't do rx. too late. t_curr = %d. timeout_us = %d\r\n", t_curr,
                timeout_us);
    sx1280_port_def.sx1280_fem_off();
    return false;
  }

  // SX1280 RX timeout: periodBase * count.
  // Using the 15.625 µs base so the API argument stays in microseconds.
  // count = remaining_us / 15.625 ≈ remaining_us / 16
  uint32_t ticks = (uint32_t)remaining_us / 16;
  if (ticks == 0) ticks = 1;
  if (ticks >= 0xFFFF) ticks = 0xFFFE;
  uint16_t count = (uint16_t)ticks;
  p[0] = SX1280_PERIOD_15_625_US;  // <-- was SX1280_PERIOD_1MS
  p[1] = (uint8_t)((count >> 8) & 0xFF);
  p[2] = (uint8_t)(count & 0xFF);

  return sx1280_cmd(SX1280_CMD_SET_RX, p, 3);
}

bool sx1280_set_standby(void) {
  uint8_t p = SX1280_STDBY_RC;
  return sx1280_cmd(SX1280_CMD_SET_STANDBY, &p, 1);
}

uint8_t sx1280_get_mode(void) {
  uint8_t tx[2] = {SX1280_CMD_GET_STATUS, 0};
  uint8_t rx[2];
  if (sx1280_port_def.sx1280_wait_busy(2) != 0) return 0xFF;  // can't read -> unknown
  sx1280_xfer(tx, rx, 2);
  return (rx[0] >> 5) & 0x7;
}

int sx1280_poll_rx(uint8_t* out, uint8_t* outlen) {
  uint8_t tx[3 + NetworkConfig::radio_msg_size];
  uint8_t rx[3 + NetworkConfig::radio_msg_size];
  uint8_t plen, poff;

  /* GetRxBufferStatus -> payload length (rx[2]) + start offset (rx[3]). */
  tx[0] = SX1280_CMD_GET_RXBUFFERSTATUS;
  tx[1] = 0x00;
  tx[2] = 0x00;
  tx[3] = 0x00;
  sx1280_xfer(tx, rx, 4);
  plen = NetworkConfig::radio_msg_size;
  poff = rx[3];

  if (plen != NetworkConfig::radio_msg_size) {
    UART_PRINT(COLOR_RED "WHY IS PLEN NOT OF PROPER SIZE\r\n");
  }

  /* ReadBuffer: one dummy byte after the offset; data starts at rx index 3. */
  tx[0] = SX1280_CMD_READ_BUFFER;
  tx[1] = poff;
  for (uint8_t i = 0; i < (uint8_t)(1 + plen); i++) {
    tx[2 + i] = 0x00;
  }
  sx1280_xfer(tx, rx, (uint16_t)(3 + plen));
  for (uint8_t i = 0; i < plen; i++) {
    out[i] = rx[3 + i];
  }
  *outlen = plen;

  return 1;
}

/* Poll RADIO_BUSY until it reads low, or timeout. 0 = ready, -1 = timeout. */

/* Full-duplex blocking transfer with software CS framing. */
void sx1280_xfer(const uint8_t* tx, uint8_t* rx, uint16_t len) {
  static int counter = 0;
  ++counter;
  sx1280_port_def.sx1280_write_cs(0);
  sx1280_port_def.sx1280_transmit_receive(tx, rx, len);
  sx1280_port_def.sx1280_write_cs(1);
  --counter;
  if (counter != 0) {
    UART_PRINTF(COLOR_RED "COUNTER IS NOT ZERO!!!!!!\r\n");
  }
}

/* Send a command opcode followed by nparams parameter bytes. params may be
 * NULL when nparams == 0. Waits for BUSY low before issuing. */
bool sx1280_cmd(uint8_t opcode, const uint8_t* params, uint8_t nparams) {
  uint8_t tx[1 + NetworkConfig::radio_msg_size];
  uint8_t rx[1 + NetworkConfig::radio_msg_size];

  tx[0] = opcode;
  for (uint8_t i = 0; i < nparams; i++) {
    tx[1 + i] = params[i];
  }

  if (sx1280_port_def.sx1280_wait_busy(2) == -1) {
    UART_PRINTF(COLOR_RED "[sx1280_cmda]: wait busy" COLOR_RESET "\r\n");
    sx1280_port_def.sx1280_fem_off();
    return false;
  }
  sx1280_xfer(tx, rx, (uint16_t)(1 + nparams));
  return true;
}

void sx1280_write_register(uint16_t addr, const uint8_t* data, uint8_t len) {
  uint8_t tx[3 + NetworkConfig::radio_msg_size];
  uint8_t rx[3 + NetworkConfig::radio_msg_size];

  tx[0] = SX1280_CMD_WRITE_REGISTER;
  tx[1] = (uint8_t)((addr >> 8) & 0xFF);
  tx[2] = (uint8_t)(addr & 0xFF);
  for (uint8_t i = 0; i < len; i++) {
    tx[3 + i] = data[i];
  }

  if (sx1280_port_def.sx1280_wait_busy(2) == -1) {
    UART_PRINTF(COLOR_RED "[sx1280_write_register]: failed wait busy" COLOR_RESET "\r\n");
  }
  sx1280_xfer(tx, rx, (uint16_t)(3 + len)); /* rx don't-care */
}

void sx1280_read_register(uint16_t addr, uint8_t* out, uint8_t len) {
  uint8_t tx[4 + NetworkConfig::radio_msg_size] = {0};
  uint8_t rx[4 + NetworkConfig::radio_msg_size] = {0};

  tx[0] = SX1280_CMD_READ_REGISTER;
  tx[1] = (uint8_t)((addr >> 8) & 0xFF);
  tx[2] = (uint8_t)(addr & 0xFF);
  /* tx[3] is the mandatory dummy NOP byte; tx[4..] clock the data out (0x00). */

  if (sx1280_port_def.sx1280_wait_busy(2) == -1) {
    UART_PRINTF(COLOR_RED "[sx1280_read_register]: wait busy" COLOR_RESET "\r\n");
  }
  sx1280_xfer(tx, rx, (uint16_t)(4 + len));

  for (uint8_t i = 0; i < len; i++) {
    out[i] = rx[4 + i];
  }
}

int sx1280_config_gfsk(void) {
  uint8_t p[8];
  uint8_t freq[3];
  uint8_t sync[5] = {SX1280_SYNC0, SX1280_SYNC1, SX1280_SYNC2, SX1280_SYNC3, SX1280_SYNC4};
  uint8_t rb[5] = {0};
  uint8_t tx[2];
  uint8_t status[2] = {0};
  uint32_t freqReg;
  uint8_t mode;
  int sync_ok;

  /* Datasheet 14.1.1 ordering. */

  /* 1. Standby. */
  p[0] = SX1280_STDBY_RC;
  sx1280_cmd(SX1280_CMD_SET_STANDBY, p, 1);

  /* 2. Packet type = GFSK. */
  p[0] = SX1280_PACKET_TYPE_GFSK;
  sx1280_cmd(SX1280_CMD_SET_PACKETTYPE, p, 1);

  /* 3. RF frequency: freqReg = FREQ_HZ * 2^18 / XTAL_HZ (integer math). */
  freqReg = (uint32_t)(((uint64_t)SX1280_FREQ_HZ << 18) / SX1280_XTAL_HZ);
  freq[0] = (uint8_t)((freqReg >> 16) & 0xFF);
  freq[1] = (uint8_t)((freqReg >> 8) & 0xFF);
  freq[2] = (uint8_t)(freqReg & 0xFF);
  sx1280_cmd(SX1280_CMD_SET_RFFREQUENCY, freq, 3);

  /* 4. Buffer base addresses: txBase=0, rxBase=0. */
  p[0] = 0x00;
  p[1] = 0x00;
  sx1280_cmd(SX1280_CMD_SET_BUFFERBASEADDRESS, p, 2);

  /* 5. Modulation params: BR 1.0 Mb/s / BW 2.4 MHz, mod index 1.0, BT 0.5. */
  p[0] = SX1280_GFSK_BR_1000_BW_2400;
  p[1] = SX1280_GFSK_MOD_IND_1_00;
  p[2] = SX1280_GFSK_BT_0_5;
  sx1280_cmd(SX1280_CMD_SET_MODULATIONPARAMS, p, 3);

  /* 6. Packet params: 16-bit preamble, 5-byte sync, sync match 1, fixed-length
     header, N-byte payload, 2-byte CRC, whitening off. */
  p[0] = SX1280_GFSK_PREAMBLE_16;
  p[1] = SX1280_GFSK_SYNCLEN_5B;
  p[2] = SX1280_GFSK_SYNCMATCH_1;
  p[3] = SX1280_GFSK_HEADER_FIXED;
  p[4] = NetworkConfig::radio_msg_size;
  p[5] = SX1280_GFSK_CRC_OFF;           // Turn off the hardware crc
  p[6] = SX1280_GFSK_WHITENING_ENABLE;  // TODO: OFF/ENABLE. CRC ERRORS
  sx1280_cmd(SX1280_CMD_SET_PACKETPARAMS, p, 7);
  UART_PRINTF("[Sx1280ConfigGFSK]: CRC(hw)=OFF. GFSK Payload Len = %u\r\n",
              (unsigned)NetworkConfig::radio_msg_size);

  /* 7. Sync word (5 bytes) into Sync Address 1. */
  sx1280_write_register(SX1280_SYNCWORD1_ADDR, sync, 5);

  /* 7b. CRC polynomial (CCITT 0x1021) + seed (0xFFFF). The reset-default
     polynomial (0xFFFF) is not a valid CRC poly, so it must be set or the
     2-byte CRC won't compute consistently across the two boards. */
  {
    uint8_t crc_poly[2] = {0x10, 0x21};
    uint8_t crc_seed[2] = {0xFF, 0xFF};
    sx1280_write_register(SX1280_CRC_POLY_ADDR, crc_poly, 2);
    sx1280_write_register(SX1280_CRC_SEED_ADDR, crc_seed, 2);
  }

  /* 8. TX params (power kept low for the FEM input). */
  p[0] = SX1280_TX_POWER;
  p[1] = SX1280_RAMP_20US;
  sx1280_cmd(SX1280_CMD_SET_TXPARAMS, p, 2);
  UART_PRINTF("[Sx1280ConfigGFSK]: TX power = %d (Pout = %d dBm)\r\n", SX1280_TX_POWER,
              SX1280_TX_POWER - 18);

  /* 9. DIO/IRQ params: irqMask, DIO1Mask=same, DIO2=0, DIO3=0. */
  p[0] = (uint8_t)((SX1280_IRQ_MASK >> 8) & 0xFF);
  p[1] = (uint8_t)(SX1280_IRQ_MASK & 0xFF);
  p[2] = p[0];
  p[3] = p[1];
  p[4] = 0x00;
  p[5] = 0x00;
  p[6] = 0x00;
  p[7] = 0x00;
  sx1280_cmd(SX1280_CMD_SET_DIOIRQPARAMS, p, 8);

  UART_PRINTF("[Sx1280ConfigGFSK]: GFSK config applied\r\n");

  /* Verify: sync-word readback. */
  sx1280_read_register(SX1280_SYNCWORD1_ADDR, rb, 5);
  sync_ok = (rb[0] == sync[0] && rb[1] == sync[1] && rb[2] == sync[2] && rb[3] == sync[3] &&
             rb[4] == sync[4]);
  UART_PRINTF("[Sx1280ConfigGFSK]: sync readback %02X %02X %02X %02X %02X -> %s\r\n", rb[0], rb[1],
              rb[2], rb[3], rb[4], sync_ok ? "MATCH" : "MISMATCH");

  /* Verify: CRC polynomial readback (expect 10 21). */
  {
    uint8_t crcrb[2] = {0};
    sx1280_read_register(SX1280_CRC_POLY_ADDR, crcrb, 2);
    UART_PRINTF("[Sx1280ConfigGFSK]: CRC poly readback %02X %02X\r\n", crcrb[0], crcrb[1]);
  }

  /* Verify: status / circuit mode (expect STDBY_RC = 0x2). */
  tx[0] = SX1280_CMD_GET_STATUS;
  tx[1] = 0x00;
  sx1280_port_def.sx1280_wait_busy(10);
  sx1280_xfer(tx, status, 2);
  mode = (status[0] >> 5) & 0x7;
  UART_PRINTF("[Sx1280ConfigGFSK]: post-config status 0x%02X -> mode 0x%X\r\n", status[0], mode);

  return (sync_ok && mode == 0x2) ? 0 : -1;
}

void sx1280_print_config_check(void) {
  static const uint8_t sync[5] = {SX1280_SYNC0, SX1280_SYNC1, SX1280_SYNC2, SX1280_SYNC3,
                                  SX1280_SYNC4};
  uint8_t rb[5] = {0};
  uint8_t tx[2];
  uint8_t status[2] = {0};
  int sync_ok;
  uint8_t mode;

  sx1280_read_register(SX1280_SYNCWORD1_ADDR, rb, 5);
  sync_ok = (rb[0] == sync[0] && rb[1] == sync[1] && rb[2] == sync[2] && rb[3] == sync[3] &&
             rb[4] == sync[4]);

  tx[0] = SX1280_CMD_GET_STATUS;
  tx[1] = 0x00;
  sx1280_port_def.sx1280_wait_busy(10);
  sx1280_xfer(tx, status, 2);
  mode = (status[0] >> 5) & 0x7;

  UART_PRINTF("SX1280: sync %02X %02X %02X %02X %02X -> %s | status 0x%02X mode 0x%X\r\n", rb[0],
              rb[1], rb[2], rb[3], rb[4], sync_ok ? "MATCH" : "MISMATCH", status[0], mode);
}

void sx1280_clear_irq(uint16_t mask) {
  uint8_t p[2] = {(uint8_t)((mask >> 8) & 0xFF), (uint8_t)(mask & 0xFF)};
  sx1280_cmd(SX1280_CMD_CLR_IRQSTATUS, p, 2);
}

uint16_t sx1280_get_irq(void) {
  uint8_t tx[4] = {SX1280_CMD_GET_IRQSTATUS, 0x00, 0x00, 0x00};
  uint8_t rx[4] = {0};

  if (sx1280_port_def.sx1280_wait_busy(2) == -1) {
    UART_PRINTF(COLOR_RED "[sx1280_get_irq]: wait busy" COLOR_RESET "\r\n");
  }
  sx1280_xfer(tx, rx, 4);
  return (uint16_t)(((uint16_t)rx[2] << 8) | rx[3]);
}

uint16_t crc16_ccitt(const uint8_t* data, uint8_t len) {
  uint16_t crc = 0xFFFF;

  while (len--) {
    uint8_t index = (crc >> 8) ^ *data++;
    crc = (crc << 8) ^ crc16_table[index];
  }

  return crc;
}

void frame_build(uint8_t buf[NetworkConfig::radio_msg_size], uint8_t seq, const uint8_t* msg) {
  static_assert(NetworkConfig::radio_msg_size == NetworkConfig::radio_msg_payload_size + 4);

  uint8_t payload_len = NetworkConfig::radio_msg_payload_size;
  // (uint8_t)len;

  // 1. Header
  buf[0] = seq;
  buf[1] = payload_len;

  // 2. Payload
  memcpy(&buf[2], msg, payload_len);

  // 3. Zero padding
  // memset(&buf[2 + payload_len], 0, NetworkConfig::radio_msg_payload_size - payload_len);

  uint16_t crc = crc16_ccitt(buf, NetworkConfig::radio_msg_size - 2);

  buf[NetworkConfig::radio_msg_size - 2] = (uint8_t)(crc >> 8);
  buf[NetworkConfig::radio_msg_size - 1] = (uint8_t)(crc & 0xFF);
}

int FrameParse(const uint8_t buf[NetworkConfig::radio_msg_size], uint8_t* seq,
               uint8_t msg_out[NetworkConfig::radio_msg_payload_size + 1]) {
  uint16_t crc = crc16_ccitt(buf, NetworkConfig::radio_msg_size - 2);
  uint16_t rx_crc = (uint16_t)(((uint16_t)buf[NetworkConfig::radio_msg_size - 2] << 8) |
                               buf[NetworkConfig::radio_msg_size - 1]);

  // TODO: WHY IT FAILS???
  if (crc != rx_crc) {
    UART_PRINTF(COLOR_RED "[FrameParse]: sw crc mismatch (calc %04X rx %04X)" COLOR_RESET "\r\n",
                crc, rx_crc);
    return 0;
  }

  *seq = buf[0];
  uint8_t n = buf[1];

  if (n > NetworkConfig::radio_msg_payload_size) {
    return 0;
  }
  memcpy(msg_out, &buf[2], n);
  msg_out[n] = '\0';
  return 1;
}

int sx1280_rx_wait(uint8_t* out, uint8_t* outlen, uint32_t timeout_ms) {
  uint32_t start = sx1280_port_def.hal_get_tick();

  while ((sx1280_port_def.hal_get_tick() - start) < timeout_ms) {
    if (sx1280_poll_rx(out, outlen)) {
      return 1;
    }
  }
  return 0;
}

void sx1280_get_status() {
  uint8_t tx[2] = {SX1280_CMD_GET_STATUS, 0};
  uint8_t rx[2];

  sx1280_xfer(tx, rx, 2);

  // uint8_t mode = (rx[0] >> 5) & 0x7;
  // UART_PRINTF("mode=%u\r\n", mode);
}