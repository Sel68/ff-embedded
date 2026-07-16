#ifndef SYSTEM_TIME_H
#define SYSTEM_TIME_H

#include "tim.h"

class SystemTime {
 public:
  static TIM_HandleTypeDef htim16;
  static void DelayUsInit();

 private:
  SystemTime() {}
};

#endif  // SYSTEM_TIME_H