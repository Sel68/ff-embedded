#ifndef SYSTEM_TIME_H
#define SYSTEM_TIME_H

#include "tim.h"

class SystemTime {
 public:
  static void Init();
  static void DelayUs(uint16_t us);
  static inline uint16_t CurrentTimeUs() { return TIM16->CNT; }

 private:
  SystemTime() {}
};

#endif  // SYSTEM_TIME_H