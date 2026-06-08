#ifndef FLASH_POWER_BOARD_H
#define FLASH_POWER_BOARD_H

#include "main.h"
#include "tca9539.h"
#include "usart.h"

/* One driver in the flash table: name, its bootloader UART, and its TCA9539
   reset/boot pin ids (TCA9539_P0/P1 convention). */
typedef struct {
  const char* name;
  UART_HandleTypeDef* huart;
  uint8_t reset_pin;
  uint8_t boot_pin;
  const uint8_t* image;      /* firmware image flashed into this driver  */
  const uint32_t* image_len; /* its length (points at the _len constant)  */
  uint8_t flash_this_run;    /* 1 = (re)flash now; 0 = leave it running   */
} motor_drv_t;

/* The five STSPIN32F0 drivers. Pins per the power-board map; UARTs per CubeMX.
   ONE-SHOT this build: only the Dribbler is (re)flashed, and with the open-loop
   SPIN image. M1..M4 carry flash_this_run = 0 so they are never entered, erased,
   or rewritten — they keep running the blink app already in their flash. */
static const motor_drv_t s_drivers[] = {
    {"M1", &huart1, TCA9539_P1(4), TCA9539_P1(5), motor_blink_fw, &motor_blink_fw_len, 0},
    {"M2", &huart7, TCA9539_P0(4), TCA9539_P0(5), motor_blink_fw, &motor_blink_fw_len, 0},
    {"M3", &huart4, TCA9539_P1(0), TCA9539_P1(1), motor_blink_fw, &motor_blink_fw_len, 0},
    {"M4", &huart3, TCA9539_P1(2), TCA9539_P1(3), motor_blink_fw, &motor_blink_fw_len, 0},
    {"Dribbler", &huart5, TCA9539_P0(2), TCA9539_P0(3), motor_spin_fw, &motor_spin_fw_len, 1},
};
#define MOTORBL_NUM_DRIVERS (sizeof(s_drivers) / sizeof(s_drivers[0]))

// 1, [2], 3, 4, 5, [6], 7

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
    printf("TCA9539 init: OK (expander ACK)\r\n");
    motorbl_flash_all();
  } else {
    printf("TCA9539 init: FAIL (no ACK on 0xE8)\r\n");
  }
  /* Print the per-driver summary ONCE; the Dribbler is now booted and the main
     loop becomes a UART5->COM16 passthrough of whatever it sends back. */
  motorbl_print_summary();
}

#endif // FLASH_POWER_BOARD_H