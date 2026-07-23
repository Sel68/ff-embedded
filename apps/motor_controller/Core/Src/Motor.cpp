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
#include "usart.h"

#define PI 3.141592

Motor motor;

extern DMA_HandleTypeDef hdma_usart1_rx;

void Motor::ResetState() {
  // 0. Wait for 1 second
  for (int i = 0; i < 100; ++i) {
    SystemTime::DelayUs(20000);
  }
  // 1. Do some error recovery. Think how
  // 1. Clear the TIM1 Break Interrupt Flag (SR_BIF)
  __HAL_TIM_CLEAR_IT(&htim1, TIM_IT_BREAK);

  // 2. Re-enable the main output register (MOE)
  TIM1->BDTR |= TIM_BDTR_MOE;
  current_duty = 2.f;
  motor_state = MotorState::NORMAL;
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
  // HAL_ADC_Start_DMA(&adc.hadc, (uint32_t*)adc.dmaData, numCurSamples);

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

  uint8_t initial_hall = (uint8_t)(HallA_GPIO_Port->IDR & 0x07);

  UpdateCommutation(initial_hall);  // align outputs to current rotor position before spinning
  last_hall_state = initial_hall;

  t_start = TIM16->CNT;
}

void Motor::SetDutyPercent(float percent) {
  if (percent < 0.0f) percent = 0.0f;
  if (percent > MotorConstants::max_duty) percent = MotorConstants::max_duty;  // For safety
  current_duty_frac = (uint16_t)((percent * inv_100) * (float)TIM1->ARR);
}

void Motor::ControlStep() {
  uint16_t now = static_cast<uint16_t>(TIM16->CNT);
  static uint16_t prev = now;
  uint16_t diff = static_cast<uint16_t>(now - prev);
  prev = now;
  if (diff > 100) {
    UART_PRINTF("diff %d\r\n", diff);
  }

  HallStep();

  // Is 1ms passed?
  if (static_cast<uint16_t>(now - t_start) < (slow_control_step_rate_us)) return;
  t_start = now;

  SlowControlStep();
}

void Motor::HallStep() {
  // 1. Read hall: TIM2->SR
  uint32_t sr = TIM2->SR;

  // 2. Interrupt occured? i.e, Hall position changed: TIM_SR_CC1IF. See notes
  if (!(sr & TIM_SR_CC1IF)) return;

  // 3. Are we processing data too slowly? TIM2->CCR1 has not read yet and the new one came
  if (sr & TIM_SR_CC1OF) {
    UART_PRINTF("overcapture\r\n");
    TIM2->SR = ~TIM_SR_CC1OF;  // clear
  }

  // Reading CCR1 clears the latched interrupt flag (CC1F only)
  hall_dt_us = TIM2->CCR1;  //  TODO: / 48;

  // Read hall
  hall_state = (GPIOA->IDR & 0x07);
  // // while (hall_state == 7) hall_state = (HallA_GPIO_Port->IDR & 0x07);
  // uint8_t hall_state_b = (GPIOA->IDR & 0x07);
  // // while (hall_state_b == 7) hall_state_b = (HallA_GPIO_Port->IDR & 0x07);
  // uint8_t hall_state_c = (GPIOA->IDR & 0x07);
  // // while (hall_state_c == 7) hall_state_c = (HallA_GPIO_Port->IDR & 0x07);

  // if (hall_state != hall_state_b || hall_state_b != hall_state_c) {
  //   UART_PRINTF("what %d %d %d\r\n", hall_state, hall_state_b, hall_state_c);
  //   // hall_state = (hall_state + hall_state_b + hall_state_c + hall_state_d + hall_state_e) /
  //   // 5;
  // }

  // Bad sector
  if (hall_state == 0 || hall_state == 7) return;

  // No change
  if (hall_state == last_hall_state) return;

  // 2. Update commutation if needed
  UpdateCommutation(hall_state);

  last_hall_state = hall_state;
}

void Motor::UpdateCommutation(uint8_t hall_state_) {
  // Log
  update_commutation = true;

  // VALID?
  // if (hall_state_ != kAdjacent[last_hall_state]) {
  // if (last_hall_state != 0xFF) {
  // if (hall_state_ == kBack[last_hall_state]) {
  // UART_PRINTF("back %d -> %d\r\n", last_hall_state, hall_state_);
  // } else {
  // UART_PRINTF("skip %d -> %d\r\n", last_hall_state, hall_state_);
  // }
  // }
  // }

  // Failure
  if (motor_state == MotorState::FAULT) return;

  // Commutation
  if (forward_direction) {
    next_hall_step = commutation_table[hall_state_];
  } else {
    next_hall_step = reverse_commutation_table[hall_state_];
  }

  uint32_t ccer = 0;
  ccer |= PhaseCcerBits(0, next_hall_step.a);
  ccer |= PhaseCcerBits(1, next_hall_step.b);
  ccer |= PhaseCcerBits(2, next_hall_step.c);
  TIM1->CCER = ccer;

  // Update
  TIM1->EGR = TIM_EGR_COMG;
}

uint32_t Motor::PhaseCcerBits(uint32_t idx, PwmPhaseState state) {
  const uint32_t shift = idx * 4;  // CCER bit offset 0/4/8

  // Pick up the CCR_Channel
  volatile uint32_t* ccr = (&TIM1->CCR1 + idx);

  switch (state) {
    case PwmPhaseState::HIGH:
      // When we store a set value in CCR, then on the output, whenever CNT < CCR, then PWM will
      // be high and low otherwise Here, duty = percentage of ARR. eg, 95% duty means 0.95 * ARR
      // If ARR = 1199, then PWM will be high for CNT = [0, 1139] and low for CNT = [1140, 1199]
      *ccr = current_duty_frac;

      // Channel 1 => 5 << 0 => 5   = 0000 0000 0101 = ? C1E and C1NE
      // Channel 2 => 5 << 4 => 5   = 0000 0101 0000 = ? C1E and C1NE
      // Channel 3 => 5 << 8 => 5   = 0101 0000 0000 = ? C1E and C1NE
      return 0x5u << shift;
    case PwmPhaseState::LOW:
      *ccr = 0;
      // Channel 2 => 5 << 1 => 50  = 0000 0101 0000 = ? C1E and C1NE
      return 0x5u << shift;
    case PwmPhaseState::OFF:
    // Do nothing
    default:
      return 0;
  }
}

void Motor::RestartFromStop() {
  uint8_t h = (uint8_t)(GPIOA->IDR & 0x07);
  if (h != 0 && h != 7) {
    last_hall_state = 0xFF;  // force UpdateCommutation to treat as fresh
    UpdateCommutation(h);
    last_hall_state = h;
  }
}

void Motor::SpeedStep() {
  current_duty += duty_setpoint;

  // clamp
  if (current_duty > MotorConstants::max_duty)
    current_duty = MotorConstants::max_duty;
  else if (current_duty < 1.f) {
    current_duty = 1.f;
    // last_hall_state = 0xff;
  }

  SetDutyPercent(current_duty);
}

void Motor::SlowControlStep() {
  switch (motor_state) {
    case MotorState::NORMAL:
      //   HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);  // LED ON
      SpeedStep();
      ReceiveCommandStep();
      LoggingStep();
      break;
    case MotorState::FAULT:
      // HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);  // LED OFF
      RecoverFault();
      break;
    default:
      break;
  };
}

void Motor::ReceiveCommandStep() {
  // UART_PRINTF("recv\r\n");
  static uint16_t rxTail = 0;
  // static uint16_t i = 0;
  // int prev = duty_setpoint;

  if (!received_command) return;
  received_command = false;

  // Read the command
  uint16_t head = current_size;
  while (rxTail != head) {
    if (((head - rxTail + 64) % 64) >= (int)sizeof(int32_t)) {
      int32_t value;
      memcpy(&value, &rx_dma_buffer[rxTail], sizeof(value));
      rxTail = (rxTail + sizeof(value)) & 63;

      if (value > 0) {
        // UART_PRINTF("fast\r\n");
        duty_setpoint = 0.08;
        forward_direction = true;
      } else if (value == 0) {
        // UART_PRINTF("slow\r\n");
        duty_setpoint = -0.15f;
      } else {
        // UART_PRINTF("reverse\r\n");
        duty_setpoint = 0.08;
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
  ResetState();
  LoggingStep();
};

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size) {
  if (huart->Instance == USART1) {
    HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
    motor.current_size = Size;
    motor.received_command = true;
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
  if (huart->Instance == USART1) {
  }
}
