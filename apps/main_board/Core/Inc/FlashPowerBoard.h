#ifndef FLASH_POWER_BOARD_H
#define FLASH_POWER_BOARD_H

#include "main.h"
#include "tca9539.h"
#include "usart.h"
#include "Uart.h"
#include "stbootloader.h"
#include "motor_controller_bin.h"

/* Per-driver flash+run outcome (each *_ok is 1 = PASS). */
typedef struct {
  uint8_t sync_ok;    /* reached the bootloader (0x7F -> ACK)     */
  uint8_t getid_ok;   /* GET + GET-ID both succeeded              */
  uint16_t pid;       /* product ID from GET-ID                   */
  uint8_t erase_ok;   /* mass-erase ACKed                         */
  uint8_t write_ok;   /* whole image written, every chunk ACKed   */
  uint8_t verify_ok;  /* read-back exactly matched the image      */
  uint8_t boot_ok;    /* reset into the flashed app (BOOT0 low)   */
  uint8_t overall_ok; /* every essential stage passed             */
} motorbl_result_t;

/* One driver in the flash table: name, its bootloader UART, and its TCA9539
   reset/boot pin ids (TCA9539_P0/P1 convention). */
typedef struct {
  const char* name;
  UART_HandleTypeDef* huart;
  uint8_t reset_pin;
  uint8_t boot_pin;
  const uint8_t* image;      /* firmware image flashed into this driver  */
  const unsigned int* image_len; /* its length (points at the _len constant)  */
  uint8_t flash_this_run;    /* 1 = (re)flash now; 0 = leave it running   */
} motor_drv_t;

/* The five STSPIN32F0 drivers. Pins per the power-board map; UARTs per CubeMX.
   ONE-SHOT this build: only the Dribbler is (re)flashed, and with the open-loop
   SPIN image. M1..M4 carry flash_this_run = 0 so they are never entered, erased,
   or rewritten — they keep running the blink app already in their flash. */
static const motor_drv_t s_drivers[] = {
    {"M1", &huart1, TCA9539_P1(4), TCA9539_P1(5), motor_controller_bin, &motor_controller_bin_len, 1},
    {"M2", &huart7, TCA9539_P0(4), TCA9539_P0(5), motor_controller_bin, &motor_controller_bin_len, 1},
    {"M3", &huart4, TCA9539_P1(0), TCA9539_P1(1), motor_controller_bin, &motor_controller_bin_len, 1},
    {"M4", &huart3, TCA9539_P1(2), TCA9539_P1(3), motor_controller_bin, &motor_controller_bin_len, 1},
    // {"Dribbler", &huart5, TCA9539_P0(2), TCA9539_P0(3), motor_spin_fw, &motor_spin_fw_len, 1},
};
#define MOTORBL_NUM_DRIVERS (sizeof(s_drivers) / sizeof(s_drivers[0]))

static motorbl_result_t s_results[MOTORBL_NUM_DRIVERS];
// 1, [2], 3, 4, 5, [6], 7

/* Flash ONE driver: enter bootloader (retry) -> sync -> GET/GET-ID ->
   program_image -> if verified, boot via a real reset. Fills *res. Never hangs:
   every UART op is bounded by the stbootloader timeouts, and on any failure it
   records the stage and returns so the caller moves on to the next driver. */
static void motorbl_flash_one(const motor_drv_t* d, motorbl_result_t* res) {
  stbl_result_t r = STBL_TIMEOUT;

  memset(res, 0, sizeof(*res));

  /* Enter bootloader + sync, a few retries (first 0x7F can race ROM start-up). */
  for (int attempt = 0; attempt < 5; attempt++) {
    tca9539_enter_bootloader(d->reset_pin, d->boot_pin);
    r = stbl_sync(d->huart);
    if (r == STBL_ACK) {
      break;
    }
  }
  if (r != STBL_ACK) {
    return; /* sync failed -> later stages stay FAIL; caller continues */
  }
  res->sync_ok = 1;

  /* GET / GET-ID (PID is handy per driver). */
  {
    uint8_t ver = 0, ext = 0;
    uint16_t pid = 0;
    if (stbl_get(d->huart, &ver, &ext) == STBL_ACK && stbl_get_id(d->huart, &pid) == STBL_ACK) {
      res->getid_ok = 1;
      res->pid = pid;
    }
  }

  /* Erase + write + verify the shared blink image. */
  {
    stbl_prog_result_t pr = stbl_program_image(d->huart, STBL_FLASH_BASE, d->image, *d->image_len);
    res->erase_ok = pr.erase_ok;
    res->write_ok = pr.write_ok;
    res->verify_ok = pr.verified;

    /* Only boot if verified. Boot via real reset (BOOT0 low + NRST pulse): on
       Cortex-M0 there is no VTOR, so the bootloader Go would leave the vector
       table wrong and the app would hang. This is the last time we touch this
       driver's reset/boot pins — the print loop never does. */
    if (pr.verified) {
      res->boot_ok = (tca9539_run(d->reset_pin, d->boot_pin) == HAL_OK) ? 1 : 0;
    }
  }

  res->overall_ok =
      res->sync_ok && res->erase_ok && res->write_ok && res->verify_ok && res->boot_ok;
}

/* Flash the drivers flagged for THIS run, in table order. ONE-SHOT: only rows
   with flash_this_run == 1 are touched (this build: the Dribbler alone). Skipped
   rows are never entered, erased, or reflashed — their reset/boot pins are never
   driven, so an already-running app keeps running. CRITICAL: a failing driver
   records FAIL and we CONTINUE — one bad driver never aborts the rest. */
static void motorbl_flash_all(void) {
  for (uint32_t i = 0; i < MOTORBL_NUM_DRIVERS; i++) {
    if (!s_drivers[i].flash_this_run) {
      memset(&s_results[i], 0, sizeof(s_results[i])); /* not flashed this run */
      continue;
    }
    motorbl_flash_one(&s_drivers[i], &s_results[i]);
  }
}

void FlashPowerBoard() {
  /* Motor-driver flashing: configure the TCA9539, then ONCE flash only the rows
   flagged for this run (one-shot: the Dribbler, with the open-loop spin image)
   and boot it if it verified. M1..M4 are left untouched, still running blink.
   The main loop afterwards is a UART5->COM16 passthrough — it never re-enters a
   bootloader (that would reset a driver out of its running app). */
  if (tca9539_init() == HAL_OK) {
    UART_PRINTF("TCA9539 init: OK (expander ACK)\r\n");
    motorbl_flash_all();
  } else {
    UART_PRINTF("TCA9539 init: FAIL (no ACK on 0xE8)\r\n");
  }
  /* Print the per-driver summary ONCE; the Dribbler is now booted and the main
     loop becomes a UART5->COM16 passthrough of whatever it sends back. */
  // motorbl_print_summary();
}

#endif // FLASH_POWER_BOARD_H