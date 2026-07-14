#include "Interrupts.h"

#include <math.h>

#include "Motor.h"

volatile uint32_t last_capture = 0;

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance != TIM2) return;

  uint32_t capture = 0;

  switch (htim->Channel) {
    case HAL_TIM_ACTIVE_CHANNEL_1:
      capture = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
      break;

    case HAL_TIM_ACTIVE_CHANNEL_2:
      capture = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
      break;

    case HAL_TIM_ACTIVE_CHANNEL_3:
      capture = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);
      break;

    default:
      return;
  }

  motor.hall_dt = capture - last_capture;  // Handles timer wraparound
  last_capture = capture;

  motor.update_commutation = true;
}

// TIM1 Break event - hardware has already forced MOE=0 by the time this
// ISR runs (that's the whole point of a hardware break input). This is
//  just software becoming aware of it.
void HAL_TIMEx_BreakCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance == TIM1) {
    motor.breakFaultPending = 1;  // for logging

    motor.ForceOutputsOff();
    motor.s_fault_active = 1;
  }
}

// ADC analog watchdog on PA4 (current) tripped - this is a software/ISR
// path (STM32F031 has no ADC-watchdog-to-TIM1-break silicon link), so it
// is secondary to the STSPIN32F0A's own hardware OCP->BKIN path, not a
// replacement for it.
void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef* hadc) {
  if (hadc->Instance == ADC1) {
    motor.adcFaultPending = 1;  // for logging
    motor.EnterFault();
  }
}

/* End of each regular conversion. STM32F0 ADC in scan/forward mode
 * converts enabled channels in ascending channel-number order, so with
 * CH3 (voltage) and CH4 (current) both enabled, CH3 completes first each
 * scan regardless of the order you picked them in CubeMX. Verify this on
 * the bench with a known voltage before trusting g_adc_voltage_raw. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
  if (hadc->Instance != ADC1) {
    return;
  }

  uint16_t val = (uint16_t)HAL_ADC_GetValue(hadc);

  if (motor.s_adc_seq_rank == 0) {
    motor.g_adc_voltage_raw = val;
    motor.s_adc_seq_rank = 1;
  } else {
    motor.g_adc_current_raw = val;
    motor.s_adc_seq_rank = 0;
    HAL_ADC_Start_IT(hadc); /* re-arm for the next TIM1-triggered scan */
  }
}

// Speed loop
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance == TIM14) {
    uint16_t enc_current_cnt = TIM3->CNT;
    int16_t delta = (int16_t)(enc_current_cnt - motor.enc_last_cnt);
    motor.enc_last_cnt = enc_current_cnt;
    motor.g_speed_mrad_s = ((int32_t)delta * SPEED_SCALE_MRAD_PER_COUNT) / 1000L;
    float speed_rad_s = (float)motor.g_speed_mrad_s / 1000.0f;

    // rate-limit the PID's output ceiling/floor around its previous output,
    // reusing PIDController's built-in anti-windup clamping
    float max_step = BLDC_RAMP_RATE_PCT_S * motor.speed_controller.T;
    motor.speed_controller.limMax =
        fminf(BLDC_MAX_DUTY_PCT, motor.speed_controller.out + max_step);
    motor.speed_controller.limMin = fmaxf(0.0f, motor.speed_controller.out - max_step);

    float duty_cmd = motor.speed_controller.Update(motor.g_target_speed, speed_rad_s);
    motor.SetDutyPercent(duty_cmd);
  }
}