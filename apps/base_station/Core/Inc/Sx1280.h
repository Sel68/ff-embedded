#ifndef SX1280_H
#define SX1280_H

#include <stdint.h>

#include "main.h"

/*
 * SX1280 2.4 GHz radio — "first contact" driver (base station port).
 *
 * Scope is intentionally minimal: power the rail, reset, wait for BUSY low,
 * read the chip status and print it. NO frequency / modem / packet config yet.
 *
 * Bus: SPI2 (hspi2), software CS on RADIO_CS (PB12, active-low, idle high).
 * Pins (labels from main.h): RADIO_PWR=PB0 (rail enable, active-high),
 * SX_RESET=PB9 (reset, active-low), RADIO_BUSY=PB11 (input, high = busy).
 * FEM (SKY66112): FEM_ANTSEL=PB8 driven LOW once at power-on (selects ANT1),
 * FEM_CPS/CRX/CTX left low (FEM off). Blocking/polling only — no IRQ, no DMA.
 *
 * Logging goes to printf, which is retargeted to the USB CDC port here.
 */

/* SX1280 command opcodes (datasheet command set). */
#define SX1280_CMD_SET_STANDBY 0x80 /* parameter: standby config byte */
#define SX1280_STDBY_RC 0x00        /* SetStandby param: RC 13 MHz oscillator */
#define SX1280_CMD_GET_STATUS 0xC0  /* returns status byte(s) */

/* Register access. ReadRegister requires one dummy NOP byte after the address
 * before the data starts (see sx1280_read_register). */
#define SX1280_CMD_WRITE_REGISTER 0x18
#define SX1280_CMD_READ_REGISTER 0x19

/* Config command set + parameters (IDENTICAL values to the mainboard). */
#define SX1280_CMD_SET_PACKETTYPE 0x8A
#define SX1280_CMD_SET_RFFREQUENCY 0x86
#define SX1280_CMD_SET_TXPARAMS 0x8E
#define SX1280_PACKET_TYPE_GFSK 0x00
#define SX1280_XTAL_HZ 52000000UL
#define SX1280_FREQ_HZ 2440000000UL
// SAFE DEFAULT: minimum TX power. Safe to power on with NO antenna connected.
// For range testing, raise toward 18 max (0 dBm SX1280 -> ~+21 dBm via FEM), and ONLY with an
// antenna connected. Never exceed 18 (FEM RFIN abs-max +5 dBm).
#define SX1280_TX_POWER \
  0 /* SetTxParams power; Pout = -18 + power = -18 dBm (FEM output ~-4 dBm) */
#define SX1280_RAMP_20US 0xE0

/* ---- GFSK configuration (IDENTICAL values on mainboard + base station) ---- */
#define SX1280_CMD_SET_BUFFERBASEADDRESS 0x8F
#define SX1280_CMD_SET_MODULATIONPARAMS 0x8B
#define SX1280_CMD_SET_PACKETPARAMS 0x8C
#define SX1280_CMD_SET_DIOIRQPARAMS 0x8D

/* GFSK modulation params (SetModulationParams). */
#define SX1280_GFSK_BR_1000_BW_2400 0x4C
#define SX1280_GFSK_MOD_IND_1_00 0x03
#define SX1280_GFSK_BT_0_5 0x20

/* GFSK packet params (SetPacketParams). */
#define SX1280_GFSK_PREAMBLE_16 0x30
#define SX1280_GFSK_SYNCLEN_5B 0x08
#define SX1280_GFSK_SYNCMATCH_1 0x10
#define SX1280_GFSK_HEADER_FIXED 0x00
#define SX1280_GFSK_PAYLOAD_LEN 32
#define SX1280_GFSK_CRC_2B 0x20
#define SX1280_GFSK_CRC_OFF 0x00
#define SX1280_GFSK_WHITENING_OFF 0x08

/* GFSK sync word (5 bytes), written to regs 0x09CE..0x09D2. */
#define SX1280_SYNC0 0x91
#define SX1280_SYNC1 0x72
#define SX1280_SYNC2 0xC5
#define SX1280_SYNC3 0x3E
#define SX1280_SYNC4 0xA8
#define SX1280_SYNCWORD1_ADDR 0x09CE

/* GFSK CRC registers (default 0xFFFF poly is invalid -> must be set). */
#define SX1280_CRC_POLY_ADDR 0x09C6 /* CCITT 0x1021 */
#define SX1280_CRC_SEED_ADDR 0x09C8 /* seed 0xFFFF */

/* IRQ mask: TX_DONE|RX_DONE|CRC_ERROR|RX_TX_TIMEOUT = 0x4043. */
#define SX1280_IRQ_MASK 0x4043

/* ---- Packet TX/RX operations (IDENTICAL values on both boards) ---- */
#define SX1280_CMD_WRITE_BUFFER 0x1A
#define SX1280_CMD_READ_BUFFER 0x1B
#define SX1280_CMD_SET_TX 0x83
#define SX1280_CMD_SET_RX 0x82
#define SX1280_CMD_GET_RXBUFFERSTATUS 0x17
#define SX1280_CMD_GET_IRQSTATUS 0x15
#define SX1280_CMD_CLR_IRQSTATUS 0x97

#define SX1280_IRQ_TX_DONE 0x0001
#define SX1280_IRQ_RX_DONE 0x0002
#define SX1280_IRQ_CRC_ERROR 0x0040
#define SX1280_IRQ_RX_TX_TIMEOUT 0x4000

#define SX1280_PERIOD_1MS 0x02 /* SetTx/SetRx timeout base = 1 ms */

/* Power up, reset, wait for ready, read status (SetStandby + GetStatus) and
 * print each step over the debug console. Returns 0 on success, -1 if BUSY
 * never goes low (chip not responding). */
int sx1280_first_contact(void);

/* Write len bytes to the register at addr (big-endian address). Blocking. */
void sx1280_write_register(uint16_t addr, const uint8_t* data, uint8_t len);

/* Read len bytes from the register at addr into out (big-endian address).
 * Accounts for the SX1280's mandatory dummy NOP byte after the address. */
void sx1280_read_register(uint16_t addr, uint8_t* out, uint8_t len);

/* Apply the shared GFSK radio configuration (must be identical to the mainboard
 * for the two to link). Config only — no TX/RX. Verifies the sync-word readback
 * and that the chip is in STDBY_RC afterwards. Returns 0 if both hold, -1
 * otherwise. */
int sx1280_config_gfsk(void);

/* Lightweight re-verify (read-only): reads the sync word + GetStatus and prints
 * a single-line summary. Does NOT re-configure the radio. */
void sx1280_print_config_check(void);

/* Clear the IRQ status bits in mask (mask=0xFFFF clears all). */
void sx1280_clear_irq(uint16_t mask);

/* Read the 16-bit IRQ status register. */
uint16_t sx1280_get_irq(void);

/* Transmit one GFSK packet (FEM switched to TX for the duration). Blocks until
 * TX_DONE or timeout. Returns 0 if TX_DONE seen, -1 otherwise. */
int sx1280_tx_packet(const uint8_t* payload, uint8_t len);

/* Put the radio into continuous RX (FEM switched to RX). */
void sx1280_start_rx(void);

/* Non-blocking RX poll. Returns 1 if a packet was received (payload copied to
 * out, length in *outlen, *crc_ok set), 0 if nothing yet. */
int sx1280_poll_rx(uint8_t* out, uint8_t* outlen, uint8_t* crc_ok);

/* ---- Software framing + CRC (identical on both boards) ---- */

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, MSB-first, no reflect/xorout. */
uint16_t crc16_ccitt(const uint8_t* data, uint8_t len);

/* Build a 32-byte frame: [0]=seq, [1]=len (msg capped 28), [2..]=msg, zero-pad
 * through [29], [30..31]=CRC16 over bytes [0..29] (big-endian). */
void frame_build(uint8_t buf[32], uint8_t seq, const char* msg);

/* Parse a 32-byte frame. Returns 1 and fills *seq + msg_out (null-terminated) if
 * the CRC matches, 0 otherwise. */
int frame_parse(const uint8_t buf[32], uint8_t* seq, char msg_out[29]);

/* Wait (busy-poll) for a packet while already in RX. Returns 1 with payload in
 * out (length via outlen), or 0 once timeout_ms has elapsed. */
int sx1280_rx_wait(uint8_t* out, uint8_t* outlen, uint32_t timeout_ms);

#endif /* SX1280_H */
