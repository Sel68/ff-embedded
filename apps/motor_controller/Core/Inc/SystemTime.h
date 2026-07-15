#ifndef SYSTEM_TIME_H
#define SYSTEM_TIME_H

#include "tim.h"

class SystemTime {
 public:
  static TIM_HandleTypeDef htim16;
  static void DelayUsInit();

  static inline void DelayUs(uint16_t us) {
    uint16_t start = TIM16->CNT;
    while ((uint16_t)(TIM16->CNT - start) < us) {
    }
  }

 private:
  SystemTime() {}
};

#endif  // SYSTEM_TIME_H