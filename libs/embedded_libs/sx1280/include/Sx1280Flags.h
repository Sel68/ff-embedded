#ifndef SX1280_FLAGS_H
#define SX1280_FLAGS_H

#include "NetworkConfig.h"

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
#define SX1280_TX_POWER 18 /* SetTxParams power; Pout = -18 + power = -18 dBm (FEM output ~-4 dBm) */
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
#define SX1280_GFSK_PAYLOAD_LEN 255

static_assert(NetworkConfig::radio_msg_size == SX1280_GFSK_PAYLOAD_LEN,
              "radio_msg_size must equal the SX1280 GFSK fixed payload length");

#define SX1280_GFSK_CRC_2B 0x20
#define SX1280_GFSK_CRC_OFF 0x00
#define SX1280_GFSK_WHITENING_OFF 0x08
#define SX1280_GFSK_WHITENING_ENABLE 0x00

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

#endif  // SX1280_FLAGS_H