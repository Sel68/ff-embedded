#ifndef MAINBOARD_MAIN_H
#define MAINBOARD_MAIN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h7xx_hal.h"

extern uint8_t device_id;
// static constexpr uint8_t device_id = 1;  // DEVICE_ID;

void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* MAINBOARD_MAIN_H */
