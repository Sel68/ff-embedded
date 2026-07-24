#include "Sx1280Conf.h"
#include "Uart.h"
#include "main.h"
#include "spi.h"
#include "stm32h7xx_hal_conf.h"
#include "TaskManager.h"
#include "FreeRTOS.h"
#include "semphr.h"

static void sx1280_write_pwr(bool set) {
  HAL_GPIO_WritePin(RADIO_PWR_GPIO_Port, RADIO_PWR_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void sx1280_write_cs(bool set) {
  HAL_GPIO_WritePin(RADIO_CS_GPIO_Port, RADIO_CS_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void sx1280_write_rst(bool set) {
  HAL_GPIO_WritePin(RADIO_RST_GPIO_Port, RADIO_RST_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static bool sx1280_read_busy(void) {
  // 0: Reset
  // 1: Set
  return (HAL_GPIO_ReadPin(RADIO_BUSY_GPIO_Port, RADIO_BUSY_Pin) == GPIO_PIN_SET);
}

// Binary semaphore: given by HAL_SPI_TxRxCpltCallback when DMA finishes.
static SemaphoreHandle_t radio_spi_done_sem = nullptr;

// Called from HAL_SPI_TxRxCpltCallback (SpiTask.cpp) inside the ISR.
extern "C" void sx1280_spi_dma_done_callback(void) {
  if (radio_spi_done_sem == nullptr) return;
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(radio_spi_done_sem, &woken);
  portYIELD_FROM_ISR(woken);
}

static void sx1280_transmit_receive(const uint8_t* tx, uint8_t* rx, uint16_t len) {
  // Lazy-create the semaphore once (safe: only CommTask calls this).
  if (radio_spi_done_sem == nullptr) {
    radio_spi_done_sem = xSemaphoreCreateBinary();
  }

  if (len > 256) return;

  uint8_t* const dma_tx_buf = (uint8_t*)0x30000400;
  uint8_t* const dma_rx_buf = (uint8_t*)0x30000500;

  if (tx != nullptr) {
    memcpy(dma_tx_buf, tx, len);
  } else {
    memset(dma_tx_buf, 0, len);
  }

  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_DMA(&hspi1, dma_tx_buf, dma_rx_buf, len);
  if (status != HAL_OK) {
    return;
  }

  // Block this FreeRTOS task until the DMA ISR signals completion.
  xSemaphoreTake(radio_spi_done_sem, portMAX_DELAY);

  if (rx != nullptr) {
    memcpy(rx, dma_rx_buf, len);
  }
}

static uint32_t hal_get_tick() { return HAL_GetTick(); }

static void fem_write_cps(bool set) {
  HAL_GPIO_WritePin(FEM_GPIO_Port, FEM_CPS_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void fem_write_crx(bool set) {
  HAL_GPIO_WritePin(FEM_GPIO_Port, FEM_CRX_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void fem_write_ctx(bool set) {
  HAL_GPIO_WritePin(FEM_GPIO_Port, FEM_CTX_Pin, set ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void sx1280_fem_off(void) {
  // fem_write_cps(0);
  // fem_write_crx(0);
  // fem_write_ctx(0);
}

static void sx1280_fem_rx(void) {
  HAL_GPIO_WritePin(FEM_GPIO_Port, FEM_CPS_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(FEM_GPIO_Port, FEM_CRX_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(FEM_GPIO_Port, FEM_CTX_Pin, GPIO_PIN_RESET);
}

static void sx1280_fem_tx(void) {
  /*
    CTX = Transmission
    CRX = Reception
  */
  HAL_GPIO_WritePin(FEM_GPIO_Port, FEM_CPS_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(FEM_GPIO_Port, FEM_CRX_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(FEM_GPIO_Port, FEM_CTX_Pin, GPIO_PIN_SET);
}

static void fem_write_ant(bool set) { return; }

static void delay_ms(int ms) { HAL_Delay(ms); }

static int sx1280_wait_busy(uint32_t timeout_ms);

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

  xSemaphoreTake(robot.radio.chip_busy_sem, 0);  // drop any stale edge
  if (sx1280_read_busy() == 0) return 0;         // fell during the clear

  if (xSemaphoreTake(robot.radio.chip_busy_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) return 0;

  return -1;
}