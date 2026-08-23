#include "Motor.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include <cstring>

#include "MotorFlags.h"
#include <cstring>

#include "MotorFlags.h"
#include "PidController.h"
#include "Uart.h"
#include "adc.h"
#include "main.h"
#include "tim.h"
#include "usart.h"

#define PI 3.141592

Motor motor;

void Motor::ResetState() {
  // 1. Clear the TIM1 Break Interrupt Flag (SR_BIF)
  // If break source is still asserted, then hardware with set MOE again. Good
  TIM1->SR = ~TIM_SR_BIF;

  // 2. Re-establish the commutation pattern
  Init();

  if (motor_state == MotorState::FAULT) {
    SystemTime::DelayUs(50'000);
    return;
  }

  // 2. Re-enable the main output register (MOE)
  TIM1->BDTR |= TIM_BDTR_MOE;
}

void Motor::ForceOutputsOff(void) {
  TIM1->CCER = 0;  // all six outputs disconnected
  TIM1->EGR = TIM_EGR_COMG;
}

void Motor::EnterFault(MotorFault fault_type_) {
  /* Software-forced break: clear MOE immediately regardless of cause. */
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  ForceOutputsOff();

  current_duty = 0.f;
  current_duty_frac = TIM1->ARR + 1u;

  fault_type = fault_type_;
  motor_state = MotorState::FAULT;
}

uint8_t Motor::rx_dma_buffer[MotorComm::msg_size];

bool Motor::HallValid(uint8_t sector) {
  if (sector == 0 || sector == 7) return false;
  return true;
}

void Motor::Init(void) {
  fault_type = MotorFault::NONE;
  motor_state = MotorState::NORMAL;

  // DIRECTLY GIVING IT HIGH DUTY CAUSES OVERCURRENT, RAISING THE INTERRUPT
  current_duty = 0;
  SetDutyPercent(current_duty);

  uint8_t initial_hall = (uint8_t)(HallA_GPIO_Port->IDR & 0x07);

  if (!HallValid(initial_hall)) {
    EnterFault(MotorFault::INVALID_HALL);
    return;
  }

  // Align outputs to current rotor position
  UpdateCommutation(initial_hall);
  last_hall_state = initial_hall;

  // Drain hall
  TIM2->SR = ~(TIM_SR_CC1IF | TIM_SR_CC1OF);
  t_start = TIM16->CNT;

  UART_PRINTF("hey\r\n");
}

void Motor::SetDutyPercent(float percent) {
  if (percent < 0.0f) percent = 0.0f;
  if (percent > MotorConstants::max_duty) percent = MotorConstants::max_duty;  // For safety
  current_duty_frac = (uint16_t)((1.f - percent * inv_100) * (float)TIM1->ARR);
  ApplyDuty();
}

void Motor::ControlStep() {
  // 0. Make sure we are running this every 100us (10 KHz)
  uint16_t now = TIM16->CNT;
  dt = static_cast<uint16_t>(now - prev);
  prev = now;
  // if (dt > 100) UART_PRINTF("[Motor::ControlStep]: dt = %d\r\n", dt);

  if (motor_state == MotorState::NORMAL) {
    HallStep(dt);
  }

  // Is 1ms passed?
  if (static_cast<uint16_t>(now - t_start) < (slow_control_step_rate_us)) return;
  t_start = now;

  SlowControlStep();
}

void Motor::SendMotorMessage() {
  // id
  motor_info[0] = 1;  // motor_id;

  // dt
  motor_info[1] = (uint8_t)dt;
  motor_info[2] = (uint8_t)(dt >> 8);

  // state
  motor_info[3] = 5;  // (uint8_t)motor_state;

  // fault
  motor_info[4] = (uint8_t)fault_type;

  // encoder
  motor_info[5] = 0x00;  // encoder_ticks & 0xf;
  motor_info[6] = 0x00;  // (encoder_ticks >> 8) & 0xf;
  motor_info[7] = 0x00;  // (encoder_ticks >> 16) & 0xf;
  motor_info[8] = 0x00;  // (encoder_ticks >> 24) & 0xf;

  motor_info[9] = 0xfe;
  motor_info[10] = 0xff;

  // Send
  // uart_print(motor_info, MotorComm::msg_size - 4);
}

void Motor::CheckStall() {}

void Motor::ApplyDuty() {
  TIM1->CCR1 = current_duty_frac;
  TIM1->CCR2 = current_duty_frac;
  TIM1->CCR3 = current_duty_frac;
}

uint8_t Motor::PredictHallUsingEncoder(uint16_t encoder) {
  // find angle
  uint16_t angle = (360.f - 360.f * encoder / (TIM3->ARR + 1));
  // find the pole
  uint8_t pole = angle / 72;  // for ith pole, the angle is [72i, 72i + 71]
  // pole = 0 means angle [0, 72)
  // pole = 1 means angle [72, 144)
  // pole = 2 means angle [144, 216)
  // pole = 3 means angle [216, 288)
  // pole = 4 means angle [288, 360)
  uint16_t angle_in_pole = angle - pole * 72;
  // pole = 0 means angle [0, 72)
  // pole = 1 means angle [72, 144) - 72 = [0, 72)
  // pole = 2 means angle [144, 216) - 144 = [0, 72)
  // now we have angle between 0 to 72
  // uint8_t angle_id = angle_in_pole / 12;
  uint8_t angle_id = ((angle_in_pole + 6) / 12) % 6;
  // for angle [0, 6) we have id 0
  // for angle [6, 12) we have id 1
  // for angle [12, 18) we have id 1

  return forward_direction ? angle_to_hall_sector[angle_id]
                           : angle_to_reverse_hall_sector[angle_id];
}

void Motor::HallStep(uint16_t dt) {
  // 1. Read hall: TIM2->SR
  uint32_t sr = TIM2->SR;

  // 2. Interrupt occured? i.e, Hall position changed: TIM_SR_CC1IF. See notes
  if (!(sr & TIM_SR_CC1IF)) {
    hall_idle_us += dt;
    CheckStall();
    return;
  }

  // 3. Are we processing data too slowly? TIM2->CCR1 has not read yet and the new one came
  if (sr & TIM_SR_CC1OF) {
    // EnterFault(MotorFault::HALL_OVERCAPTURE);
    // TIM2->SR = ~TIM_SR_CC1OF;  // clear
    // return;
  }

  // Reading CCR1 clears the latched interrupt flag (CC1F only)
  hall_dt_us = TIM2->CCR1;  // TODO: / 48
  hall_idle_us = 0;

  // Read hall
  hall_state = (uint8_t)(GPIOA->IDR & 0x07u);

  // First time hall edge seen, initialize encoder
  // if (initialize_encoder) {
  //   initialize_encoder = false;
  //   initial_encoder = encoder_table[hall_state];
  //   TIM3->CNT = initial_encoder;
  //   UART_PRINTF("Initial values: Hall = %d. Encoder = %d\r\n", hall_state, initial_encoder);
  // } else {
  //   // Encoder
  //   uint16_t encoder = TIM3->CCR3;
  //   uint8_t predicted_hall_state = PredictHallUsingEncoder(encoder);
  //   uint16_t angle = 360.f * encoder / (TIM3->ARR + 1);
  //   // UART_PRINTF("Hall %d. Encoder %d. Angle %d. Predi %d\r\n", hall_state, encoder, angle,
  //   // predicted_hall_state);
  //   if (predicted_hall_state != hall_state) {
  //     UART_PRINTF("ERROR! Predicted %d. Hall %d\r\n", predicted_hall_state, hall_state);
  //     hall_state = predicted_hall_state; // TODO: Look into this
  //   }
  // }

  // Bad sector
  if (hall_state == 0 || hall_state == 7) {
    EnterFault(MotorFault::INVALID_HALL);
    return;
  }

  // No change
  if (hall_state == last_hall_state) return;

  // Update comm
  UpdateCommutation(hall_state);

  last_hall_state = hall_state;
}

void Motor::UpdateCommutation(uint8_t hall_state_) {
  // Log
  update_commutation = true;

  // Next comm
  next_hall_step =
      forward_direction ? commutation_table[hall_state_] : reverse_commutation_table[hall_state_];

  uint32_t ccmr1 = 0, ccmr2 = 0, ccer = 0;

  ApplyPhase(0, next_hall_step.a, ccmr1, ccer);
  ApplyPhase(1, next_hall_step.b, ccmr1, ccer);
  ApplyPhase(2, next_hall_step.c, ccmr2, ccer);

  // CH4 always PWM2: ADC trigger + encoder capture. Must be re-ORed every
  // time, or the CCER/CCMR2 assignment below would clear it.
  ccmr2 |= CCMR2_PHASE4_PWM2;
  ccer |= CCER_PHASE4_PWM2;

  TIM1->CCMR1 = ccmr1;
  TIM1->CCMR2 = ccmr2;
  TIM1->CCER = ccer;

  ApplyDuty();

  // CCPC is set, so OCxM/CCxE/CCxNE are preloaded -- COM latches them all
  // atomically. Without this the writes above have no effect.
  TIM1->EGR = TIM_EGR_COMG;

  // IMPORTANT: CCMR, CCER ==> Get Updated at COM event
  //            CCRx       ==> Get Updated at Update event
}

void Motor::ApplyPhase(uint8_t idx, PwmPhaseState state, uint32_t& ccmr, uint32_t& ccer) {
  // CCRx 1 means high-side is ON and low-side is OFF
  // CCRx 0 means high-side is OFF and low-side is ON

  // CCMRx sets the Mode. We use either OFF, which forces output (OCxREF) to low, or pwm2
  // CCERx enables our writes

  switch (state) {
    case PwmPhaseState::HIGH:  // OCxREF uses PWM2 mode
      // PWM2: OCxREF inactive while CNT < CCR, active above
      // When we store a set value in CCR, then on the output, whenever CNT < CCR, then PWM will
      // be high and low otherwise Here, duty = percentage of ARR. eg, 95% duty means 0.95 * ARR
      // If ARR = 1199, then PWM will be high for CNT = [0, 1139] and low for CNT = [1140, 1199]
      ccmr |= ccmr_pwm2_channel[idx];
      ccer |= ccer_pwm2_channel[idx];
      break;
    case PwmPhaseState::LOW:  // OCxREF inactive the whole cycle
      ccmr |= ccmr_low_channel[idx];
      ccer |= ccer_low_channel[idx];
      break;
    case PwmPhaseState::OFF:
    default:
      ccmr |= ccmr_off_channel[idx];
      ccer |= ccer_off_channel[idx];
      break;
  }
}

void Motor::RestartFromStop() {
  uint8_t h = (uint8_t)(GPIOA->IDR & 0x07);
  if (h != 0 && h != 7) {
    last_hall_state = 0xFF;
    UpdateCommutation(h);
    last_hall_state = h;
  }
}

void Motor::SpeedStep() {
  current_duty += duty_setpoint;

  // clamp
  if (current_duty > MotorConstants::max_duty)
    current_duty = MotorConstants::max_duty;
  else if (current_duty < 0.f)
    current_duty = 0.f;

  SetDutyPercent(current_duty);
}

void Motor::SlowControlStep() {
  switch (motor_state) {
    case MotorState::NORMAL:
      LED_GPIO_Port->BRR = (uint32_t)LED_Pin;  // RESET. LED ON
      SpeedStep();
      ReceiveCommandStep();
      break;
    case MotorState::FAULT:
      LED_GPIO_Port->BSRR = (uint32_t)LED_Pin;  // SET. LED OFF
      RecoverFault();
      break;
    default:
      break;
  };
}

void Motor::ReceiveCommandStep() {
  static uint16_t rxTail = 0;
  if (!received_command) return;
  received_command = false;

  // Read the command
  uint16_t head = current_size;
  while (rxTail != head) {
    if (((head - rxTail + MotorComm::msg_size) % MotorComm::msg_size) >= (int)sizeof(int32_t)) {
      int32_t value;
      memcpy(&value, &rx_dma_buffer[rxTail], sizeof(value));
      rxTail = (rxTail + sizeof(value)) & (MotorComm::msg_size - 1);

      if (value == 1) {
        UART_PRINTF("equals one\r\n");
      } else if (value > 0) {
        UART_PRINTF("fast\r\n");
        duty_setpoint = 0.03;
        forward_direction = true;
      } else if (value == 0) {
        UART_PRINTF("slow\r\n");
        duty_setpoint = -0.15f;
      } else {
        UART_PRINTF("reverse\r\n");
        duty_setpoint = 0.03;
        forward_direction = false;
      }
    } else {
      break;
    }
  }
  // if (prev < 0.0f && duty_setpoint > 0.0f) RestartFromStop();
}

void Motor::RecoverFault() {
  // 3. Reset state
  UART_PRINTF("[Recover] Fault type %d\r\n", fault_type);
  for (int i = 0; i < 500; ++i) SystemTime::DelayUs(10 * 1000);

  ResetState();
};

/*
  LATER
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
  // HAL_ADC_Start_DMA(&adc.hadc, (uint32_t*)adc.dmaData, numCurSamples);


*/