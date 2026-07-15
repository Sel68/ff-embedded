#include "Motor.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "DmaUart.h"
#include "PidController.h"
#include "Uart.h"
#include "adc.h"
#include "main.h"
#include "tim.h"

#define PI 3.141592

Motor motor;

void Motor::StartTimingStep() { t_start = TIM16->CNT; }

void Motor::FinishTimingStep() {
  uint32_t t_finish = TIM16->CNT;
  uint32_t dt = t_finish - t_start;
  if (dt > control_step_timeout_us) {
    motor_state = MotorState::FAULT;
  } else
    SystemTime::DelayUs(control_step_timeout_us - dt);
  last_dt = dt;
}

void Motor::RecoverFault() {
  // 0. LED shows we are in fault
  HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);

  // 1. Do some error recovery. Think how
  // Then motor_state = MotorState::NORMAL

  LoggingStep();
}

void Motor::ControlStep() {
  StartTimingStep();

  switch (motor_state) {
    case MotorState::NORMAL:
      HallStep();
      LoggingStep();
      break;
    case MotorState::FAULT:
      RecoverFault();
      break;
    default:
      break;
  };

  FinishTimingStep();
}

void Motor::HallStep() {
  // 1. Read hall
  uint8_t hall_state = (uint8_t)(Hall_GPIO_Port->IDR & 0x07);

  // No transition
  if (hall_state == last_hall_state) return;

  // Timestamp
  hall_dt = TIM2->CCR1;
  last_hall_state = hall_state;

  // 2. Update commutation if needed
  UpdateCommutation(hall_state);
}

void Motor::LoggingStep() {
  if (motor_state == MotorState::FAULT) {
    UART_PRINTF("[Motor::LoggingStep]: Motor fault. last dt: %d\r\n", last_dt);
  }

  if (motor.update_commutation) {
    motor.update_commutation = false;
    // TODO: 48 ??? or 1
    float rpm = 60.0f * 48e6f /
                (1.0f * hall_states_per_electrical_revolution * pole_pairs * motor.hall_dt);
    int rpm_int = (int)rpm;
    int rpm_frac = (int)((rpm - rpm_int) * 1000.0f);

    UART_PRINTF("[Motor3::Main]: RPM %d.%03d, Hall dt %lu us\r\n", rpm_int, rpm_frac,
                motor.hall_dt / 48);
  }

  if (motor.breakFaultPending) {
    motor.breakFaultPending = 0;
    UART_PRINTF("[Motor3::Main]: Break fault\r\n");
  }
  if (motor.adcFaultPending) {
    motor.adcFaultPending = 0;
    UART_PRINTF("[Motor3::Main]: ADC shows overcurrent\r\n");
  }
  if (motor.s_fault_active) {
    if (keep_printing) UART_PRINTF("[Motor3::Main]: SFA ACTIVERRENT\r\n");
    keep_printing = false;
  }
}

void Motor::SetPhase(uint32_t channel, PwmPhaseState state) {
  switch (state) {
    case PwmPhaseState::HIGH:
      // 1. Ensure PWM channels are running (in case they were turned OFF previously)
      HAL_TIM_PWM_Start(&htim1, channel);
      HAL_TIMEx_PWMN_Start(&htim1, channel);

      // 2. Drive with active duty cycle
      __HAL_TIM_SET_COMPARE(&htim1, channel, s_duty_counts);  // TIM1->CCRx = duty
      break;

    case PwmPhaseState::LOW:
      // 1. Ensure PWM channels are running
      HAL_TIM_PWM_Start(&htim1, channel);
      HAL_TIMEx_PWMN_Start(&htim1, channel);

      // 2. Drive duty to 0% (forcing high-side OFF and complementary low-side 100% ON)
      __HAL_TIM_SET_COMPARE(&htim1, channel, 0);
      break;

    case PwmPhaseState::OFF:
      [[fallthrough]];  // Explicit C++17 compiler attribute to document intentional fallthrough
    default:
      // Turn off both main and complementary outputs (Hi-Z, floating phase)
      HAL_TIM_PWM_Stop(&htim1, channel);
      HAL_TIMEx_PWMN_Stop(&htim1, channel);
      break;
  }
}

void Motor::ForceOutputsOff(void) {
  // TODO: We are not doing anything when phase is OFF???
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
  motor_state = MotorState::FAULT;
}

void Motor::UpdateCommutation(uint8_t hall_state) {
  // Log
  update_commutation = true;

  // Failure
  if (motor_state == MotorState::FAULT) {
    return;
  }

  // Bad sector
  if (hall_state == 0 || hall_state == 7) {
    EnterFault();
    return;
  }

  // Commutation
  next_hall_step = commutation_table[hall_state];
  SetPhase(TIM_CHANNEL_1, next_hall_step.a);
  SetPhase(TIM_CHANNEL_2, next_hall_step.b);
  SetPhase(TIM_CHANNEL_3, next_hall_step.c);
}

void Motor::SetDutyPercent(float percent) {
  if (percent < 0.0f) percent = 0.0f;
  if (percent > 80.0f) percent = 80.0f;  // For safety

  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
  s_duty_counts = (uint16_t)((percent * inv_100) * (float)arr);
}

void Motor::Init(void) {
  // Wait until main board reinitializes its uart. If you send too fast, it will cause
  // overrun/noise error on main board
  HAL_Delay(2000);

  motor.s_fault_active = 0;

  // Set the OC Threshold values by setting the value of STBY1 and STBY2.
  HAL_GPIO_WritePin(STBY_1_GPIO_Port, STBY_1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(STBY_2_GPIO_Port, STBY_2_Pin, GPIO_PIN_SET);

  // TODO: Look into OC_SEL
  HAL_GPIO_WritePin(OC_SEL_GPIO_Port, OC_SEL_Pin, GPIO_PIN_SET);
  SetDutyPercent(5.0f); /* fixed open-loop test speed - adjust as needed */

  // start the encoder
  // HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  // motor.enc_last_cnt = __HAL_TIM_GET_COUNTER(&htim3);

  // PID speed control
  // // TODO: FIX THESE GAINS BY TESTING
  // float Kp = 0.2f;
  // float Ki = Kp / 10.0f;
  // float T = 0.001f;  // since our speed control loop is 1KHz
  // float limMin = 0.0f;
  // float limMax = 0.0f;  // start at 0 so ramp begins from 0 speed.
  // speed_controller.Init(Kp, Ki, T, limMin, limMax);

  // start the speed loop  --- 1KHz
  // HAL_TIM_Base_Start_IT(&htim14);

  // read the value of current and voltage
  // s_adc_seq_rank = 0;
  // HAL_ADC_Start_IT(&hadc);

  // Automatic output disabled we enable the timer output expicitly
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
  TIM1->BDTR |= TIM_BDTR_MOE;
  // __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);  // add this line

  uint8_t hall_state = (uint8_t)(Hall_GPIO_Port->IDR & 0x07);

  last_hall_state = hall_state;
  last_hall_time = TIM2->CNT;
  UpdateCommutation(hall_state);  // align outputs to current rotor position before spinning
}