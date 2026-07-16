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

void Motor::RecoverFault() {
  // 1. Do some error recovery. Think how
  // Then motor_state = MotorState::NORMAL

  LoggingStep();
}

void Motor::ControlStep() {
  HallStep();

  // Is 1ms passed?
  uint16_t now = static_cast<uint16_t>(TIM16->CNT);
  uint16_t elapsed = static_cast<uint16_t>(now - t_start);

  if (elapsed >= slow_control_step_rate_us) {
    // Reset our slow-loop timestamp window
    t_start = now;

    // 3. Run the slow tasks (1 kHz rate)
    SlowControlStep();
  }
}

void Motor::SpeedStep() {
  if (current_duty > MotorConstants::max_duty) {
    current_duty = MotorConstants::max_duty;
  } else {
    current_duty += MotorConstants::duty_per_ms;
  }
  SetDutyPercent(current_duty);
}

void Motor::SlowControlStep() {
  switch (motor_state) {
    case MotorState::NORMAL:
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
      SpeedStep();
      // LoggingStep();
      break;
    case MotorState::FAULT:
      HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
      RecoverFault();
      break;
    default:
      break;
  };
}

void Motor::HallStep() {
  // 1. Read hall
  hall_state = (uint8_t)(Hall_GPIO_Port->IDR & 0x07);

  // No transition
  if (hall_state == last_hall_state) return;

  // Timestamp
  hall_dt = TIM2->CCR1;
  last_hall_state = hall_state;

  // 2. Update commutation if needed
  UpdateCommutation(hall_state);
}

void Motor::ForceOutputsOff(void) {
  TIM1->CCER = 0;  // all six outputs disconnected
  TIM1->EGR = TIM_EGR_COMG;
}

void Motor::EnterFault(void) {
  // motor.speed_controller.out = 0.0f;
  // motor.speed_controller.integrator = 0.0f;

  /* Software-forced break: clear MOE immediately regardless of cause. */
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  ForceOutputsOff();
  motor_state = MotorState::FAULT;
}

uint32_t Motor::PhaseCcerBits(uint32_t channel, PwmPhaseState state) {
  const uint32_t idx = channel >> 2;  // CH1/2/3 -> 0/1/2
  const uint32_t shift = idx * 4;     // CCER bit offset 0/4/8
  __IO uint32_t* ccr = (__IO uint32_t*)((uint32_t*)&TIM1->CCR1 + idx);

  switch (state) {
    case PwmPhaseState::HIGH:
      *ccr = current_duty_frac;
      return 0x5u << shift;
    case PwmPhaseState::LOW:
      *ccr = 0;
      return 0x5u << shift;
    case PwmPhaseState::OFF:
    // Do nothing
    default:
      return 0;
  }
}

// 1.5 ms = 1 revolution
//

void Motor::UpdateCommutation(uint8_t hall_state_) {
  // Log
  update_commutation = true;

  // Failure
  if (motor_state == MotorState::FAULT) return;

  // Bad sector
  if (hall_state_ == 0 || hall_state_ == 7) {
    current_invalid = hall_state_;
    static int invalid_hall_state = 0;
    ++invalid_hall_state;
    if (invalid_hall_state > 100) {
      invalid_hall_state = 0;
      // EnterFault();
      // fault_type = MotorFault::INVALID_COMMUTATION_STATE;
    }
    return;
  }

  // Commutation
  next_hall_step = commutation_table[hall_state_];
  TIM1->CCER = PhaseCcerBits(TIM_CHANNEL_1, next_hall_step.a) |
               PhaseCcerBits(TIM_CHANNEL_2, next_hall_step.b) |
               PhaseCcerBits(TIM_CHANNEL_3, next_hall_step.c);
  TIM1->EGR = TIM_EGR_COMG;
}

void Motor::SetDutyPercent(float percent) {
  if (percent < 0.0f) percent = 0.0f;
  if (percent > MotorConstants::max_duty) percent = MotorConstants::max_duty;  // For safety

  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
  current_duty_frac = (uint16_t)((percent * inv_100) * (float)arr);
}

void Motor::Init(void) {
  // Wait until main board reinitializes its uart. If you send too fast, it will cause
  // overrun/noise error on main board
  HAL_Delay(2000);

  fault_type = MotorFault::NONE;
  motor_state = MotorState::NORMAL;

  // Set the OC Threshold values by setting the value of STBY1 and STBY2.
  HAL_GPIO_WritePin(STBY_1_GPIO_Port, STBY_1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(STBY_2_GPIO_Port, STBY_2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(OC_SEL_GPIO_Port, OC_SEL_Pin, GPIO_PIN_SET);

  // DIRECTLY GIVING IT HIGH DUTY CAUSES OVERCURRENT, RAISING THE INTERRUPT
  SetDutyPercent(current_duty); /* fixed open-loop test speed - adjust as needed */

  // start the encoder
  // HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIMEx_HallSensor_Start(&htim2);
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

  // Enable Main Output (MOE) to let PWM drive the physical pins
  TIM1->BDTR |= TIM_BDTR_MOE;
  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);  // add this line

  uint8_t initial_hall = (uint8_t)(Hall_GPIO_Port->IDR & 0x07);

  last_hall_state = initial_hall;

  UpdateCommutation(initial_hall);  // align outputs to current rotor position before spinning

  t_start = TIM16->CNT;
}