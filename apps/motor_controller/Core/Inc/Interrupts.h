#ifndef MOTOR_INTERRUPTS_H
#define MOTOR_INTERRUPTS_H

#include "tim.h"
#include "adc.h"
#include "Interrupts.h"

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef* htim);
void HAL_TIMEx_BreakCallback(TIM_HandleTypeDef* htim);
void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef* hadc);
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc);
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim);

#endif  // MOTOR_INTERRUPTS_H