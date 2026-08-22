#include "TaskManager.h"
#include "bootloader.h"
#include "dribbler_motor_controller_bin.h"
#include "ir_controller_bin.h"
#include "motor_controller_bin.h"
#include "stdint.h"

__attribute__((weak)) unsigned char ir_controller_bin[1] = {0};
__attribute__((weak)) unsigned int ir_controller_bin_len = 0;

static const flash_driver_def f_drivers[] = {
    {"IRBoard", &huart8, TCA9539_P0(0), TCA9539_P0(1), ir_controller_bin, &ir_controller_bin_len,
     false},
    {"M1", &husart1, TCA9539_P1(4), TCA9539_P1(5), motor_controller_bin, &motor_controller_bin_len,
     true},
    {"M2", &huart7, TCA9539_P0(4), TCA9539_P0(5), motor_controller_bin, &motor_controller_bin_len,
     true},
    {"M3", &huart4, TCA9539_P1(0), TCA9539_P1(1), motor_controller_bin, &motor_controller_bin_len,
     true},
    {"M4", &husart3, TCA9539_P1(2), TCA9539_P1(3), motor_controller_bin, &motor_controller_bin_len,
     true},
    {"Dribbler", &huart5, TCA9539_P0(2), TCA9539_P0(3), dribbler_motor_controller_bin,
     &dribbler_motor_controller_bin_len, false},
};

bool FlashPowerBoard() {
  uint32_t num_drivers = (sizeof(f_drivers) / sizeof(f_drivers[0]));
  UART_PRINTF("[FlashPowerBoard]: Start %d\r\n", num_drivers);

  if (tca9539_init() != HAL_OK) {
    return false;
  }

  for (uint32_t i = 0; i < num_drivers; i++) {
    if (!f_drivers[i].flash_this_run) {
      UART_PRINTF("[FlashPowerBoard]: NOT FLASHING i = %d\r\n", i);
      continue;
    }

    // ith motor to flash
    uart_printf("Currently flashing: %s\r\n", f_drivers[i].name);
    BL_RV rv = BL_burn_firmware(f_drivers[i].huart, f_drivers[i].reset_pin, f_drivers[i].boot_pin,
                                (uint8_t*)f_drivers[i].image, (uint32_t*)(f_drivers[i].image_len));
    if (rv != BL_OKAY) {
      uart_printf("Couldn't flash: %s\r\n", f_drivers[i].name);
      return false;
    } else {
      uart_printf("Successfully flashed: %s\r\n", f_drivers[i].name);
    }
  }

  UART_PRINTF("[FlashPowerBoard]: Finish\r\n");
  return true;
}