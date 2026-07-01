#include "NetworkConfig.h"
#include "Sx1280Conf.h"
#include "TaskManager.h"
#include "Uart.h"
#include "main.h"
#include "spi.h"
#include "stm32f4xx_hal_conf.h"

extern SemaphoreHandle_t sx1280_busy_sem;

static void sx1280_write_pwr(bool set) {
  HAL_GPIO_WritePin(RADIO_GPIO_Port, RADIO_PWR_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void sx1280_write_cs(bool set) {
  HAL_GPIO_WritePin(RADIO_GPIO_Port, RADIO_CS_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void sx1280_write_rst(bool set) {
  HAL_GPIO_WritePin(RADIO_GPIO_Port, RADIO_RST_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static bool sx1280_read_busy(void) {
  // 0: Reset
  // 1: Set
  return (HAL_GPIO_ReadPin(RADIO_GPIO_Port, RADIO_BUSY_Pin) == GPIO_PIN_SET);
}

static void sx1280_transmit_receive(const uint8_t* tx, uint8_t* rx, uint16_t len) {
  // TODO: Use DMA
  HAL_StatusTypeDef status =
      HAL_SPI_TransmitReceive(&hspi2, tx, rx, len, NetworkTime::spi_timeout);
  if (status != HAL_OK) {
    UART_PRINTF(COLOR_RED "[Sx1280TransmitReceive]: Failed" COLOR_RESET "\r\n");
  }
}

static uint32_t hal_get_tick() { return HAL_GetTick(); }

static void fem_write_cps(bool set) {
  HAL_GPIO_WritePin(FEM_CPS_GPIO_Port, FEM_CPS_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void fem_write_crx(bool set) {
  HAL_GPIO_WritePin(FEM_CRX_GPIO_Port, FEM_CRX_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void fem_write_ctx(bool set) {
  HAL_GPIO_WritePin(FEM_CTX_GPIO_Port, FEM_CTX_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void sx1280_fem_off(void) {
  fem_write_cps(0);
  fem_write_crx(0);
  fem_write_ctx(0);
}

static void sx1280_fem_rx(void) {
  HAL_GPIO_WritePin(FEM_CPS_GPIO_Port, FEM_CPS_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(FEM_CRX_GPIO_Port, FEM_CRX_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(FEM_CTX_GPIO_Port, FEM_CTX_Pin, GPIO_PIN_RESET);
}

static void sx1280_fem_tx(void) {
  /*
    CTX = Transmission
    CRX = Reception
  */
  HAL_GPIO_WritePin(FEM_CPS_GPIO_Port, FEM_CPS_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(FEM_CRX_GPIO_Port, FEM_CRX_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(FEM_CTX_GPIO_Port, FEM_CTX_Pin, GPIO_PIN_SET);
}

static void fem_write_ant(bool set) {
  HAL_GPIO_WritePin(FEM_ANTSEL_GPIO_Port, FEM_ANTSEL_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static int sx1280_wait_busy(uint32_t timeout_ms);

static void delay_ms(int ms) { HAL_Delay(ms); }

Sx1280Def sx1280_port_def = {.sx1280_write_pwr = sx1280_write_pwr,
                             .sx1280_write_rst = sx1280_write_rst,
                             .sx1280_write_cs = sx1280_write_cs,
                             .sx1280_read_busy = sx1280_read_busy,
                             .sx1280_transmit_receive = sx1280_transmit_receive,
                             .hal_get_tick = hal_get_tick,
                             .sx1280_wait_busy = sx1280_wait_busy,
                             .fem_write_cps = fem_write_cps,
                             .fem_write_crx = fem_write_crx,
                             .fem_write_ctx = fem_write_ctx,
                             .fem_write_ant = fem_write_ant,
                             .sx1280_fem_off = sx1280_fem_off,
                             .sx1280_fem_rx = sx1280_fem_rx,
                             .sx1280_fem_tx = sx1280_fem_tx,
                             .delay_ms = delay_ms};

static int sx1280_wait_busy(uint32_t timeout_ms) {
  if (sx1280_read_busy() == 0) return 0;  // already ready (the common case)

  xSemaphoreTake(sx1280_busy_sem, 0);     // drop any stale edge
  if (sx1280_read_busy() == 0) return 0;  // fell during the clear

  if (xSemaphoreTake(sx1280_busy_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) return 0;

  return -1;
}