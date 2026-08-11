#include "Motor.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>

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
  // 1. Do some error recovery. Think how
  // 1. Clear the TIM1 Break Interrupt Flag (SR_BIF)
  TIM1->SR = ~TIM_SR_BIF;

  // 2. Re-enable the main output register (MOE)
  TIM1->BDTR |= TIM_BDTR_MOE;
  current_duty = 0.f;
  motor_state = MotorState::NORMAL;

  for (int i = 0; i < 100; ++i) {
    SystemTime::DelayUs(20000);
  }

  Init();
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

uint8_t Motor::rx_dma_buffer[MotorComm::msg_size];

void Motor::Init(void) {
  fault_type = MotorFault::NONE;
  motor_state = MotorState::NORMAL;

  // HAL_StatusTypeDef status =
  // HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_dma_buffer, MotorComm::msg_size);
  // __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);

  // DIRECTLY GIVING IT HIGH DUTY CAUSES OVERCURRENT, RAISING THE INTERRUPT
  SetDutyPercent(1.f); /* fixed open-loop test speed - adjust as needed */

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

  uint8_t initial_hall = (uint8_t)(HallA_GPIO_Port->IDR & 0x07);

  UpdateCommutation(initial_hall);  // align outputs to current rotor position before spinning
  last_hall_state = initial_hall;

  t_start = TIM16->CNT;
}

void Motor::SetDutyPercent(float percent) {
  if (percent < 0.0f) percent = 0.0f;
  if (percent > MotorConstants::max_duty) percent = MotorConstants::max_duty;  // For safety
  current_duty_frac = (uint16_t)((1 - percent * inv_100) * (float)TIM1->ARR);
}

void Motor::ControlStep() {
  // 0. Make sure we are running this every 100us (10 KHz)
  uint16_t now = TIM16->CNT;
  dt = static_cast<uint16_t>(now - prev);
  prev = now;
  // if (dt > 100) UART_PRINTF("[Motor::ControlStep]: dt = %d\r\n", dt);

  HallStep();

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
  uart_print(motor_info, MotorComm::msg_size - 4);
}

// void Motor::HallStep() {
//   // 1. Read hall: TIM2->SR
//   uint32_t sr = TIM2->SR;

//   // if (sr != 0) UART_PRINTF("sr = %d\r\n", sr);

//   // 2. Interrupt occured? i.e, Hall position changed: TIM_SR_CC1IF. See notes
//   if (!(sr & TIM_SR_CC1IF)) return;

//   // 3. Are we processing data too slowly? TIM2->CCR1 has not read yet and the new one came
//   if (sr & TIM_SR_CC1OF) {
//     motor_state = MotorState::FAULT;
//     fault_type = MotorFault::HALL_OVERCAPTURE;
//     TIM2->SR = ~TIM_SR_CC1OF;  // clear
//   }

//   // Reading CCR1 clears the latched interrupt flag (CC1F only)
//   hall_dt_us = TIM2->CCR1;

//   // Read hall
//   volatile uint8_t hall_state_b = 0;
//   volatile uint8_t hall_state_c = 0;
//
//   SystemTime::DelayUs(10);
//
//   for (int i = 0; i < 5; ++i) {
//     hall_state = (GPIOA->IDR & 0x07);
//     SystemTime::DelayUs(1);
//   }
//
//   for (int i = 0; i < 5; ++i) {
//     hall_state_b = (GPIOA->IDR & 0x07);
//     SystemTime::DelayUs(1);
//   }
//   for (int i = 0; i < 5; ++i) {
//     hall_state_c = (GPIOA->IDR & 0x07);
//     SystemTime::DelayUs(1);
//   }

//   if (hall_state != hall_state_b || hall_state_b != hall_state_c) {
//     // UART_PRINTF("what? %d %d %d\r\n", hall_state,
//     //             hall_state_b, hall_state_c);
//     // UART_PRINTF("Hall_dt_us: %d\r\n", hall_dt_us);
//     motor_state = MotorState::FAULT;
//     fault_type = MotorFault::NOISY_HALL_READING;
//     return;
//   }

//   // Bad sector
//   if (hall_state == 0 || hall_state == 7) return;

//   // No change
//   if (hall_state == last_hall_state) return;

//   // Update comm
//   UpdateCommutation(hall_state);

//   last_hall_state = hall_state;
// }

uint8_t Motor::ReadHallState() {
  // Reads PA0, PA1, PA2. Adjust mask/shift if your pins differ.
  return static_cast<uint8_t>(GPIOA->IDR & 0x07);
}

// void Motor::HallStep() {
//   uint32_t sr = TIM2->SR;

//   // 1. Check if a Hall edge capture event occurred
//   if (!(sr & TIM_SR_CC1IF)) return;

//   // 2. EXPLICITLY CLEAR CC1IF immediately to prevent 10kHz loop multi-triggering
//   TIM2->SR = ~TIM_SR_CC1IF;

//   // 3. Handle overcapture fault (new edge arrived before previous was read)
//   if (sr & TIM_SR_CC1OF) {
//     motor_state = MotorState::FAULT;
//     fault_type = MotorFault::HALL_OVERCAPTURE;
//     TIM2->SR = ~TIM_SR_CC1OF;
//   }

//   // 4. Latch transition time interval
//   hall_dt_us = TIM2->CCR1;

//   // 5. Read physical pin state directly
//   uint8_t current_hall = ReadHallState();

//   // 6. Reject invalid sectors (0b000 and 0b111 indicate disconnected signals)
//   if (current_hall == 0 || current_hall == 7) return;

//   // 7. Update commutation and log only on actual state change
//   if (current_hall != last_hall_state) {
//     char msg[64];
//     int len = snprintf(msg, sizeof(msg), "Hall: %u | dt: %lu us\r\n", current_hall,
//                        static_cast<unsigned long>(hall_dt_us));

//     uart_print(reinterpret_cast<const uint8_t*>(msg), len);

//     UpdateCommutation(current_hall);
//     last_hall_state = current_hall;
//   }
// }

void Motor::HallStep() {
  // 1. Read hall: TIM2->SR
  uint32_t sr = TIM2->SR;

  // 2. Interrupt occurred? i.e, Hall position changed: TIM_SR_CC1IF. See notes
  if (!(sr & TIM_SR_CC1IF)) return;

  // 3. Are we processing data too slowly? TIM2->CCR1 has not been read yet and a new one came
  if (sr & TIM_SR_CC1OF) {
    motor_state = MotorState::FAULT;
    fault_type = MotorFault::HALL_OVERCAPTURE;
    TIM2->SR = ~TIM_SR_CC1OF;  // clear
  }

  // Reading CCR1 clears the latched interrupt flag (CC1F only)
  hall_dt_us = TIM2->CCR1;

  // The three hall lines don't switch at the exact same instant (mechanical/electrical
  // skew between sensors), so give them a moment to all settle before sampling.
  SystemTime::DelayUs(10);

  constexpr int kSettleReads = 5;
  constexpr int kMaxAttempts = 3;

  bool stable = false;
  uint8_t sample = 0;

  for (int attempt = 0; attempt < kMaxAttempts && !stable; ++attempt) {
    sample = (uint8_t)(GPIOA->IDR & 0x07);
    stable = true;

    for (int i = 0; i < kSettleReads; ++i) {
      SystemTime::DelayUs(2);
      if ((uint8_t)(GPIOA->IDR & 0x07) != sample) {
        stable = false;
        break;
      }
    }

    if (!stable) {
      // Give it a bit longer to settle before the next attempt -- most of the time
      // this is just skew between hall channels finishing a transition, not real noise.
      SystemTime::DelayUs(10);
    }
  }

  if (!stable) {
    motor_state = MotorState::FAULT;
    fault_type = MotorFault::NOISY_HALL_READING;
    return;
  }

  hall_state = sample;

  // Bad sector
  if (hall_state == 0 || hall_state == 7) return;

  // No change
  if (hall_state == last_hall_state) return;

  uint8_t current_hall = ReadHallState();

  // 5. Check for invalid states (0b000 and 0b111 are illegal)
  if (current_hall == 0 || current_hall == 7) {
    return;
  }

  // 6. Print the updated state and delta time over UART
  // if (current_hall != last_hall_state) {
  //   char msg[64];
  //   int len = snprintf(msg, sizeof(msg), "Hall: %u | dt: %lu us\r\n", current_hall,
  //                      (unsigned long)hall_dt_us);

  //   // Cast to const uint8_t* to match your uart_print signature
  //   // uart_print(reinterpret_cast<const uint8_t*>(msg), len);
  // }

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

  // CCPC is set, so OCxM/CCxE/CCxNE are preloaded -- COM latches them all
  // atomically. Without this the writes above have no effect.
  TIM1->EGR = TIM_EGR_COMG;
}

void Motor::ApplyPhase(uint8_t idx, PwmPhaseState state, uint32_t& ccmr, uint32_t& ccer) {
  // CCRx 1 means high-side is ON and low-side is OFF
  // CCRx 0 means high-side is OFF and low-side is ON

  // CCMRx sets the Mode. We use either OFF, which forces output (OCxREF) to low, or pwm2
  // CCERx enables our writes

  volatile uint32_t* ccr = &TIM1->CCR1 + idx;

  switch (state) {
    case PwmPhaseState::HIGH:  // OCxREF uses PWM2 mode
      // PWM2: OCxREF inactive while CNT < CCR, active above
      // When we store a set value in CCR, then on the output, whenever CNT < CCR, then PWM will
      // be high and low otherwise Here, duty = percentage of ARR. eg, 95% duty means 0.95 * ARR
      // If ARR = 1199, then PWM will be high for CNT = [0, 1139] and low for CNT = [1140, 1199]
      *ccr = current_duty_frac;
      ccmr |= ccmr_pwm2_channel[idx];
      ccer |= ccer_pwm2_channel[idx];
      break;
    case PwmPhaseState::LOW:  // OCxREF inactive the whole cycle
      *ccr = UINT16_MAX;
      ccmr |= ccmr_pwm2_channel[idx];
      ccer |= ccer_pwm2_channel[idx];
      break;
    case PwmPhaseState::OFF:
    default:
      // ?????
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

void Motor::UpdatePwmDuty() {
  // Rewrite CCR for whichever phase(s) are currently PWM-HIGH, without touching
  // CCMR/CCER/COM (that's UpdateCommutation's job).
  if (next_hall_step.a == PwmPhaseState::HIGH) TIM1->CCR1 = current_duty_frac;
  if (next_hall_step.b == PwmPhaseState::HIGH) TIM1->CCR2 = current_duty_frac;
  if (next_hall_step.c == PwmPhaseState::HIGH) TIM1->CCR3 = current_duty_frac;
}

void Motor::SpeedStep() {
  current_duty += duty_setpoint;
  if (current_duty > MotorConstants::max_duty)
    current_duty = MotorConstants::max_duty;
  else if (current_duty <= 0) {
    current_duty = 0;
    // last_hall_state = 0xff;
    // hall_state = (GPIOA->IDR & 0x07);
    // UpdateCommutation(hall_state);
    // last_hall_state = hall_state;
  }
  SetDutyPercent(current_duty);
  UpdatePwmDuty();  // <-- always push the new duty to hardware, even if hall hasn't moved
}

void Motor::SlowControlStep() {
  switch (motor_state) {
    case MotorState::NORMAL:
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);  // LED ON
      SpeedStep();
      ReceiveCommandStep();
      // LoggingStep();
      break;
    case MotorState::FAULT:
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);  // LED OFF
      RecoverFault();
      break;
    default:
      break;
  };
}

void Motor::ReceiveCommandStep() {
  static uint16_t rxTail = 0;
  static uint32_t ms_since_last_command = 0;

  if (!received_command) {
    ms_since_last_command++;
    // Timeout of 100ms (since SlowControlStep runs every 1ms)
    if (ms_since_last_command > 100) {
      duty_setpoint = 0.0f;
      current_duty = 0.0f;
      g_target_speed = 0.0f;
    }
    return;
  }

  ms_since_last_command = 0;
  received_command = false;

  // Read the command
  uint16_t head = current_size;
  while (rxTail != head) {
    if (((head - rxTail + MotorComm::msg_size) % MotorComm::msg_size) >= (int)sizeof(int32_t)) {
      int32_t value;
      memcpy(&value, &rx_dma_buffer[rxTail], sizeof(value));
      rxTail = (rxTail + sizeof(value)) & (MotorComm::msg_size - 1);

      // UART_PRINTF("value: %d\r\n", value);

      if (value > 0) {
        // UART_PRINTF("fast\r\n");
        duty_setpoint = 0.01;
        forward_direction = true;
      } else if (value == 0) {
        // UART_PRINTF("slow\r\n");
        duty_setpoint = -0.15f;
      } else {
        // UART_PRINTF("reverse\r\n");
        duty_setpoint = 0.01;
        forward_direction = false;
      }
      value = 0;
    } else {
      break;
    }
  }
  // if (prev < 0.0f && duty_setpoint > 0.0f) RestartFromStop();
}

void Motor::RecoverFault() {
  // 3. Reset state
  ResetState();
  LoggingStep();
};