#include "Uart.h"
#include "tca9539.h"

/* CubeMX-owned I2C2 handle (Src/i2c.c). Same extern pattern as the other
 * lib/ drivers reference their bus handle. */
extern I2C_HandleTypeDef hi2c2;

/* I2C transaction timeout (ms). The expander answers immediately; 50 ms is a
 * generous ceiling that still fails fast when the device is absent. */
#define TCA9539_I2C_TIMEOUT_MS   50U

/* Settling delays (ms) around the reset/boot strobes. The driver NRST hold and
 * bootloader start-up waits are the exact values proven on M1, now shared by all
 * drivers. */
#define TCA9539_RST_PULSE_MS     1U     /* PG13 low pulse width                  */
#define TCA9539_RST_SETTLE_MS    1U     /* expander power-up after reset release  */
#define TCA9539_RESET_HOLD_MS    5U     /* driver NRST low hold                   */
#define TCA9539_BOOT_WAIT_MS     50U    /* driver ROM bootloader start-up         */

HAL_StatusTypeDef tca9539_write_reg(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c2, TCA9539_I2C_ADDR_8BIT, reg,
                             I2C_MEMADD_SIZE_8BIT, &val, 1,
                             TCA9539_I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef tca9539_read_reg(uint8_t reg, uint8_t *val)
{
    return HAL_I2C_Mem_Read(&hi2c2, TCA9539_I2C_ADDR_8BIT, reg,
                            I2C_MEMADD_SIZE_8BIT, val, 1,
                            TCA9539_I2C_TIMEOUT_MS);
}

uint8_t tca9539_present(void)
{
    /* 2 trials; HAL_OK means the 8-bit address was ACKed. */
    return (HAL_I2C_IsDeviceReady(&hi2c2, TCA9539_I2C_ADDR_8BIT, 2,
                                  TCA9539_I2C_TIMEOUT_MS) == HAL_OK) ? 1U : 0U;
}

HAL_StatusTypeDef tca9539_set_output_pin(uint8_t out_reg, uint8_t pin, uint8_t value)
{
    uint8_t cur;

    /* Read the current output latch so the other pins are preserved. */
    HAL_StatusTypeDef st = tca9539_read_reg(out_reg, &cur);
    if (st != HAL_OK)
    {
        return st;
    }

    if (value)
    {
        cur |= (uint8_t)(1U << pin);
    }
    else
    {
        cur &= (uint8_t)~(1U << pin);
    }

    return tca9539_write_reg(out_reg, cur);
}

HAL_StatusTypeDef tca9539_init(void)
{
    HAL_StatusTypeDef st;

    /* Hardware-reset the expander: SMB-RST (PG13) is active low. Pulse low,
     * release high, let it come up. */
    HAL_GPIO_WritePin(SMB_RST_GPIO_Port, SMB_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(TCA9539_RST_PULSE_MS);
    HAL_GPIO_WritePin(SMB_RST_GPIO_Port, SMB_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(TCA9539_RST_SETTLE_MS + 100);

    /* Fail clearly if the expander does not ACK after reset. */
    if (!tca9539_present())
    {
        UART_PRINTF("aaaaafdfdfa\r\n")
        ;return HAL_ERROR;
    }

    /* Latch safe default output levels on BOTH ports BEFORE the pins become
     * outputs, so no driver sees a glitch. Layout is identical per port: bits
     * 0..5 are three drivers' {NRST(even), BOOT0(odd)} pairs. 0x15 = 0001 0101
     * sets every NRST (0,2,4) high (running) and every BOOT0 (1,3,5) low. */
    st = tca9539_write_reg(TCA9539_REG_OUTPUT0, 0x15);
    if (st != HAL_OK)
    {
        return st;
    }
    st = tca9539_write_reg(TCA9539_REG_OUTPUT1, 0x15);
    if (st != HAL_OK)
    {
        return st;
    }

    /* Direction: bits 0..5 outputs (driver reset/boot lines), 6..7 inputs.
     * 0xC0 = 1100 0000, same on both ports. */
    st = tca9539_write_reg(TCA9539_REG_CONFIG0, 0xC0);
    if (st != HAL_OK)
    {
        return st;
    }
    st = tca9539_write_reg(TCA9539_REG_CONFIG1, 0xC0);
    if (st != HAL_OK)
    {
        return st;
    }

    return HAL_OK;
}

/* Drive one expander pin given as a 0..15 id (TCA9539_P0/P1): map to the right
 * Output register + bit and read-modify-write it. */
static HAL_StatusTypeDef tca9539_set_pin(uint8_t pin, uint8_t value)
{
    uint8_t reg = (pin < 8U) ? TCA9539_REG_OUTPUT0 : TCA9539_REG_OUTPUT1;
    return tca9539_set_output_pin(reg, (uint8_t)(pin & 0x07U), value);
}

HAL_StatusTypeDef tca9539_enter_bootloader(uint8_t reset_pin, uint8_t boot_pin)
{
    HAL_StatusTypeDef st;

    /* BOOT0 high: select the ROM UART bootloader for the next reset. */
    st = tca9539_set_pin(boot_pin, 1);
    if (st != HAL_OK)
    {
        return st;
    }

    /* NRST low: assert reset. */
    st = tca9539_set_pin(reset_pin, 0);
    if (st != HAL_OK)
    {
        return st;
    }
    HAL_Delay(TCA9539_RESET_HOLD_MS);

    /* NRST high: release reset with BOOT0 still high -> driver enters bootloader. */
    st = tca9539_set_pin(reset_pin, 1);
    if (st != HAL_OK)
    {
        return st;
    }

    /* Let the ROM bootloader start and be ready to auto-baud on 0x7F. */
    HAL_Delay(TCA9539_BOOT_WAIT_MS);

    return HAL_OK;
}

HAL_StatusTypeDef tca9539_run(uint8_t reset_pin, uint8_t boot_pin)
{
    HAL_StatusTypeDef st;

    /* BOOT0 low: boot from flash on the next reset. */
    st = tca9539_set_pin(boot_pin, 0);
    if (st != HAL_OK)
    {
        return st;
    }

    /* Pulse NRST low then high for a real reset into the app. */
    st = tca9539_set_pin(reset_pin, 0);
    if (st != HAL_OK)
    {
        return st;
    }
    HAL_Delay(TCA9539_RESET_HOLD_MS);

    return tca9539_set_pin(reset_pin, 1);
}
