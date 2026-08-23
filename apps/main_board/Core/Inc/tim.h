#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern TIM_HandleTypeDef htim2;

void TimersInit();

void TIM2Init();
void TIM13Init();
void TIM14Init();

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */
