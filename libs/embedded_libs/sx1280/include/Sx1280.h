#ifndef SX1280_H
#define SX1280_H

#include <stdint.h>

#include "Sx1280Flags.h"

void sx1280_xfer(const uint8_t* tx, uint8_t* rx, uint16_t len);
bool sx1280_cmd(uint8_t opcode, const uint8_t* params, uint8_t nparams);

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

uint8_t sx1280_get_mode(void);
bool sx1280_set_standby(void);

/* Clear the IRQ status bits in mask (mask=0xFFFF clears all). */
void sx1280_clear_irq(uint16_t mask);

/* Read the 16-bit IRQ status register. */
uint16_t sx1280_get_irq(void);

/* Transmit one GFSK packet (FEM switched to TX for the duration). Blocks until
 * TX_DONE or timeout. Returns 0 if TX_DONE seen, -1 otherwise. */
int sx1280_tx_packet(const uint8_t* payload, uint8_t len);

/* Put the radio into continuous RX (FEM switched to RX). */
bool sx1280_start_rx(uint32_t timeout);

/* Non-blocking RX poll. Returns 1 if a packet was received (payload copied to
 * out, length in *outlen, *crc_ok set), 0 if nothing yet. */
int sx1280_poll_rx(uint8_t* out, uint8_t* outlen);

/* ---- Software framing + CRC (identical on both boards) ---- */

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, MSB-first, no reflect/xorout. */
uint16_t crc16_ccitt(const uint8_t* data, uint8_t len);

/* Build a 32-byte frame: [0]=seq, [1]=len (msg capped 28), [2..]=msg, zero-pad
 * through [29], [30..31]=CRC16 over bytes [0..29] (big-endian). */
void frame_build(uint8_t buf[32], uint8_t seq, const uint8_t* msg);

/* Parse a 32-byte frame. Returns 1 and fills *seq + msg_out (null-terminated) if
 * the CRC matches, 0 otherwise. */
int FrameParse(const uint8_t buf[NetworkConfig::radio_msg_size], uint8_t* seq,
               uint8_t msg_out[NetworkConfig::radio_msg_payload_size + 1]);

/* Wait (busy-poll) for a packet while already in RX. Returns 1 with payload in
 * out (length via outlen), or 0 once timeout_ms has elapsed. */
int sx1280_rx_wait(uint8_t* out, uint8_t* outlen, uint32_t timeout_ms);

void sx1280_get_status();
#endif /* SX1280_H */
