#ifndef MICROSECOND_TIMER_H
#define MICROSECOND_TIMER_H

#include <cstdint>

#include "main.h"
#include "tim.h"

void MicrosecondTimerInit(void);
bool WaitUs(uint32_t us);
bool WaitUntilUs(uint32_t target_time_us);
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef* htim);

inline uint32_t GetUs(void) { return TIM2->CNT; }

#endif  // MICROSECOND_TIMER_H