#ifndef TCA9539_H
#define TCA9539_H

#include "main.h"
#include <stdint.h>

/*
 * TCA9539 16-bit I2C GPIO expander on I2C2 (hi2c2).
 *
 * On the power board it drives all five motor drivers' RESET/BOOT0 lines. The
 * bootloader-entry / run sequences are pin-parameterized so the same proven
 * timing serves every driver; each driver's bootloader UART is separate.
 *
 * Address: 7-bit 0x74 -> HAL 8-bit 0xE8.
 * Hardware reset: SMB-RST = PG13 (active low), defined in main.h as SMB_RST_*.
 */
#define TCA9539_I2C_ADDR_8BIT   0xE8U

/* Register (command byte) map. Port0 = P0.x, Port1 = P1.x. */
#define TCA9539_REG_INPUT0      0x00U
#define TCA9539_REG_INPUT1      0x01U
#define TCA9539_REG_OUTPUT0     0x02U
#define TCA9539_REG_OUTPUT1     0x03U
#define TCA9539_REG_POLARITY0   0x04U
#define TCA9539_REG_POLARITY1   0x05U
#define TCA9539_REG_CONFIG0     0x06U   /* direction: 1 = input, 0 = output */
#define TCA9539_REG_CONFIG1     0x07U

/*
 * Pin-identifier convention for the 16-bit expander: a single 0..15 index, where
 * P<port>.<bit> maps to port*8 + bit. Port0 -> 0..7, Port1 -> 8..15. The
 * sequence functions and the set-pin helper use this; pass driver control lines
 * as TCA9539_P0(bit) / TCA9539_P1(bit).
 */
#define TCA9539_P0(bit)   ((uint8_t)(bit))          /* Port0 bit -> pin 0..7  */
#define TCA9539_P1(bit)   ((uint8_t)(8U + (bit)))   /* Port1 bit -> pin 8..15 */

/* Motor-driver M1 control lines, kept as data (not hardcoded in the sequences). */
#define TCA9539_M1_RESET_PIN    TCA9539_P1(4)   /* P1.4 -> driver NRST  (1 = run, 0 = reset) */
#define TCA9539_M1_BOOT_PIN     TCA9539_P1(5)   /* P1.5 -> driver BOOT0 (1 = ROM bootloader) */

/* Low-level single-register access over hi2c2. Return the HAL status. */
HAL_StatusTypeDef tca9539_write_reg(uint8_t reg, uint8_t val);
HAL_StatusTypeDef tca9539_read_reg(uint8_t reg, uint8_t *val);

/* 1 if the expander ACKs its address on the bus, else 0. */
uint8_t tca9539_present(void);

/*
 * Hardware-reset the expander (pulse PG13 low ~1 ms, then high) and configure
 * every driver's control lines as outputs with safe defaults. On both ports the
 * layout is the same: bits 0..5 are three drivers' {NRST,BOOT0} pairs (even bit
 * = NRST, odd bit = BOOT0), bits 6..7 unused.
 *   - Config Port0 = Config Port1 = 0xC0  (bits 0..5 outputs, 6..7 inputs)
 *   - Output Port0 = Output Port1 = 0x15  (every NRST=1 run, every BOOT0=0)
 * Output levels are latched BEFORE the pins become outputs, so no driver sees a
 * glitch. Returns HAL_OK only if the expander ACKs throughout; HAL_ERROR if it
 * never answers after reset.
 */
HAL_StatusTypeDef tca9539_init(void);

/*
 * Read-modify-write a single bit of an Output Port register (0x02 or 0x03)
 * without disturbing the other pins. value != 0 sets the bit, 0 clears it.
 */
HAL_StatusTypeDef tca9539_set_output_pin(uint8_t out_reg, uint8_t pin, uint8_t value);

/*
 * Sequence a driver into the STM32 ROM (UART) bootloader, using the given
 * reset/boot pin ids (TCA9539_P0/P1): BOOT0 high, NRST low, ~5 ms, NRST high
 * (BOOT0 must still be high when reset releases), then ~50 ms for the bootloader
 * to start. Same proven timing that worked for M1. First failing HAL status, or
 * HAL_OK.
 */
HAL_StatusTypeDef tca9539_enter_bootloader(uint8_t reset_pin, uint8_t boot_pin);

/*
 * Sequence a driver into normal run (boot its flashed app): BOOT0 low, then
 * pulse NRST (low ~5 ms, then high) for a real reset so the app's vector table
 * goes live. Same proven timing that ran M1's blink.
 */
HAL_StatusTypeDef tca9539_run(uint8_t reset_pin, uint8_t boot_pin);

#endif /* TCA9539_H */
