#include "Interrupts.h"

#include <math.h>

#include "Motor.h"
#include "tim.h"

// Runs when break pin is pulled active. TIM1 Break event - hardware has already forced MOE=0 by
// the time this ISR runs (that's the whole point of a hardware break input). This is
// just software becoming aware of it.
void HAL_TIMEx_BreakCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance == TIM1) {
    motor.motor_state = MotorState::FAULT;
    motor.fault_type = MotorFault::BREAK_PIN_PULLED_ACTIVE;
    motor.ForceOutputsOff();
  }
}

// ADC analog watchdog on PA4 (current) tripped - this is a software/ISR
// path (STM32F031 has no ADC-watchdog-to-TIM1-break silicon link), so it
// is secondary to the STSPIN32F0A's own hardware OCP->BKIN path, not a
// replacement for it.
void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef* hadc) {
  if (hadc->Instance == ADC1) {
    motor.motor_state = MotorState::FAULT;
    motor.fault_type = MotorFault::ADC_PROBLEM;
    motor.EnterFault();
  }
}

bool voltage_measurement = false;
void VoltageMeasurement() {}

/* End of each regular conversion. STM32F0 ADC in scan/forward mode
 * converts enabled channels in ascending channel-number order, so with
 * CH3 (voltage) and CH4 (current) both enabled, CH3 completes first each
 * scan regardless of the order you picked them in CubeMX. Verify this on
 * the bench with a known voltage before trusting g_adc_voltage_raw. This is the same as
 * DMA1_Channel1 Callback*/
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
  if (hadc->Instance != ADC1) {
    return;
  }

  if (hadc->Init.DMAContinuousRequests == ENABLE) {
    // DMA burst complete
    HAL_ADC_Stop_DMA(hadc);
    hadc->Init.ContinuousConvMode = DISABLE;
    hadc->Init.DMAContinuousRequests = DISABLE;
    hadc->Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    HAL_ADC_Init(hadc);

    // Reconfigure for voltage
    ADC_ChannelConfTypeDef sConfig{};
    sConfig.Channel = ADC_CHANNEL_3;
    sConfig.Rank = ADC_RANK_CHANNEL_NUMBER;
    sConfig.SamplingTime =
        ADC_SAMPLETIME_1CYCLE_5;  // TODO: does voltage have same sampling rate as current?
    HAL_ADC_ConfigChannel(hadc, &sConfig);

    // Software start conversion on CH3
    HAL_ADC_Start_IT(hadc);

    voltage_measurement = true;

    // uint16_t val = (uint16_t)HAL_ADC_GetValue(hadc);

    // if (motor.s_adc_seq_rank == 0) {
    //   motor.g_adc_voltage_raw = val;
    //   motor.s_adc_seq_rank = 1;
    // } else {
    //   motor.g_adc_current_raw = val;
    //   motor.s_adc_seq_rank = 0;
    //   HAL_ADC_Start_IT(hadc); /* re-arm for the next TIM1-triggered scan */
    // }
  } else if (voltage_measurement) {
    // VoltageMeasurement();
    // Voltage
    // int volts = HAL_ADC_GetValue(hadc);
    hadc->Init.SamplingTimeCommon = ADC_SAMPLETIME_71CYCLES_5;
    HAL_ADC_Init(hadc);

    ADC_ChannelConfTypeDef ch{};
    ch.Channel = ADC_CHANNEL_TEMPSENSOR;  // enables TSEN internally
    ch.Rank = ADC_RANK_CHANNEL_NUMBER;
    HAL_ADC_ConfigChannel(hadc, &ch);
    HAL_ADC_Start_IT(hadc);

    voltage_measurement = false;
  } else {
    // temperature
    // int temperature = HAL_ADC_GetValue(hadc);

    // back to current
    hadc->Init.SamplingTimeCommon = ADC_SAMPLETIME_1CYCLE_5;
    hadc->Init.ContinuousConvMode = ENABLE;
    hadc->Init.DMAContinuousRequests = ENABLE;
    hadc->Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T1_CC4;
    hadc->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    HAL_ADC_Init(hadc);

    ADC_ChannelConfTypeDef ch{};
    ch.Channel = ADC_CHANNEL_4;
    ch.Rank = ADC_RANK_CHANNEL_NUMBER;
    HAL_ADC_ConfigChannel(hadc, &ch);

    // HAL_ADC_Start_DMA(hadc, (uint32_t*)adc.dmaData, adc.numCurSamples);
  }
}

// Speed loop
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance == TIM14) {
    // uint16_t enc_current_cnt = TIM3->CNT;
    // int16_t delta = (int16_t)(enc_current_cnt - motor.enc_last_cnt);
    // motor.enc_last_cnt = enc_current_cnt;
    // motor.g_speed_mrad_s = ((int32_t)delta * SPEED_SCALE_MRAD_PER_COUNT) / 1000L;
    // float speed_rad_s = (float)motor.g_speed_mrad_s / 1000.0f;

    // // rate-limit the PID's output ceiling/floor around its previous output,
    // // reusing PIDController's built-in anti-windup clamping
    // float max_step = BLDC_RAMP_RATE_PCT_S * motor.speed_controller.T;
    // motor.speed_controller.limMax =
    //     fminf(BLDC_MAX_DUTY_PCT, motor.speed_controller.out + max_step);
    // motor.speed_controller.limMin = fmaxf(0.0f, motor.speed_controller.out - max_step);

    // float duty_cmd = motor.speed_controller.Update(motor.g_target_speed, speed_rad_s);
    // motor.SetDutyPercent(duty_cmd);
  }
}