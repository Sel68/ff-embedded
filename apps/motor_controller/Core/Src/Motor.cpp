#include "Motor.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "DmaUart.h"
#include "PidController.h"
#include "adc.h"
#include "main.h"
#include "tim.h"

#define PI 3.141592

Motor motor;

void Motor::SetPhase(uint32_t channel, PwmPhaseState state) {
  switch (state) {
    case PwmPhaseState::HIGH:
      HAL_TIM_PWM_Start(&htim1, channel);
      HAL_TIMEx_PWMN_Start(&htim1, channel);
      __HAL_TIM_SET_COMPARE(&htim1, channel, s_duty_counts);
      break;
    case PwmPhaseState::LOW:
      HAL_TIM_PWM_Start(&htim1, channel);
      HAL_TIMEx_PWMN_Start(&htim1, channel);
      __HAL_TIM_SET_COMPARE(&htim1, channel, 0);
      break;
    case PwmPhaseState::OFF:
    // Do nothing
    default:
      HAL_TIM_PWM_Stop(&htim1, channel);
      HAL_TIMEx_PWMN_Stop(&htim1, channel);
      break;
  }
}

void Motor::ForceOutputsOff(void) {
  SetPhase(TIM_CHANNEL_1, PwmPhaseState::OFF);
  SetPhase(TIM_CHANNEL_2, PwmPhaseState::OFF);
  SetPhase(TIM_CHANNEL_3, PwmPhaseState::OFF);
}

void Motor::EnterFault(void) {
  motor.speed_controller.out = 0.0f;
  motor.speed_controller.integrator = 0.0f;

  /* Software-forced break: clear MOE immediately regardless of cause. */
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  ForceOutputsOff();
  motor.s_fault_active = 1;
}

void Motor::UpdateCommutation(void) {
  if (motor.s_fault_active) {
    return;
  }

  uint8_t h1 = (HallA_GPIO_Port->IDR & HallA_Pin) != 0;
  uint8_t h2 = (HallB_GPIO_Port->IDR & HallB_Pin) != 0;
  uint8_t h3 = (HallC_GPIO_Port->IDR & HallC_Pin) != 0;
  uint8_t sector = (h1 << 2) | (h2 << 1) | h3;  // Order: 1, 5, 4, 6, 2, 3

  if (sector == 0 || sector == 7) {
    //  Invalid Hall pattern
    motor.EnterFault();
    return;
  }

  const CommutationState* step = &commutation_table[sector];
  SetPhase(TIM_CHANNEL_1, step->a);
  SetPhase(TIM_CHANNEL_2, step->b);
  SetPhase(TIM_CHANNEL_3, step->c);
}

void Motor::SetDutyPercent(float percent) {
  if (percent < 0.0f) percent = 0.0f;
  if (percent > 80.0f) percent = 80.0f;  // For safety

  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
  s_duty_counts = (uint16_t)((percent * inv_100) * (float)arr);
}

uint8_t Motor::HasFault(void) { return s_fault_active; }

void Motor::ClearFault(void) {
  s_fault_active = 0;
  __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
  TIM1->BDTR |= TIM_BDTR_MOE;
  UpdateCommutation(); /* resync to wherever the rotor is now */
}

void Motor::Init(void) {
  motor.s_fault_active = 0;

  // Set the OC Threshold values by setting the value of STBY1 and STBY2.
  HAL_GPIO_WritePin(STBY_1_GPIO_Port, STBY_1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(STBY_2_GPIO_Port, STBY_2_Pin, GPIO_PIN_SET);

  // TODO: Look into OC_SEL
  HAL_GPIO_WritePin(OC_SEL_GPIO_Port, OC_SEL_Pin, GPIO_PIN_SET);
  SetDutyPercent(5.0f); /* fixed open-loop test speed - adjust as needed */
  /*
    5%      250
    10%     500
    15%
    20%     1000
  */

 // start the three hall sensors. With XOR Activation enabled, we start only channel 1
 // HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1);
 // HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_2);
 // HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_3);
 HAL_TIMEx_HallSensor_Start_IT(&htim2);

  // start the encoder
  // HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  // motor.enc_last_cnt = __HAL_TIM_GET_COUNTER(&htim3);

  // PID speed control
  // TODO: FIX THESE GAINS BY TESTING
  float Kp = 0.2f;
  float Ki = Kp / 10.0f;
  float T = 0.001f;  // since our speed control loop is 1KHz
  float limMin = 0.0f;
  float limMax = 0.0f;  // start at 0 so ramp begins from 0 speed.
  speed_controller.Init(Kp, Ki, T, limMin, limMax);

  // start the speed loop  --- 1KHz
  // HAL_TIM_Base_Start_IT(&htim14);

  // read the value of current and voltage
  s_adc_seq_rank = 0;
  // HAL_ADC_Start_IT(&hadc);

  // Automatic o  utput disabled we enable the timer output expicitly
  TIM1->BDTR |= TIM_BDTR_MOE;
  // __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);  // add this line

  UpdateCommutation();  // align outputs to current rotor position before spinning
}