#ifndef BLDC_MOTOR_H
#define BLDC_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include <cstring>

#include "MotorConfig.h"
#include "PidController.h"
#include "SystemTime.h"
#include "Uart.h"
#include "usart.h"

// PID
#define SPEED_SCALE_MRAD_PER_COUNT 272708L
#define BLDC_MAX_DUTY_PCT 15.0f
#define BLDC_RAMP_TIME_SEC 1.0f
#define BLDC_RAMP_RATE_PCT_S (BLDC_MAX_DUTY_PCT / BLDC_RAMP_TIME_SEC)

enum class PwmPhaseState { OFF = 0, LOW, HIGH };

struct CommutationState {
  PwmPhaseState a, b, c;
};

// Index = Hall_GPIO_Port->IDR & 0x07  ==  (PA2 << 2) | (PA1 << 1) | PA0
//         i.e. bit0 = HallA (PA0), bit1 = HallB (PA1), bit2 = HallC (PA2)
static constexpr CommutationState commutation_table[8] = {
    /* 0 (000) */ {PwmPhaseState::OFF, PwmPhaseState::OFF, PwmPhaseState::OFF}, /* invalid */
    /* 1 (001) */ {PwmPhaseState::HIGH, PwmPhaseState::OFF, PwmPhaseState::LOW},
    /* 2 (010) */ {PwmPhaseState::LOW, PwmPhaseState::HIGH, PwmPhaseState::OFF},
    /* 3 (011) */ {PwmPhaseState::OFF, PwmPhaseState::HIGH, PwmPhaseState::LOW},
    /* 4 (100) */ {PwmPhaseState::OFF, PwmPhaseState::LOW, PwmPhaseState::HIGH},
    /* 5 (101) */ {PwmPhaseState::HIGH, PwmPhaseState::LOW, PwmPhaseState::OFF},
    /* 6 (110) */ {PwmPhaseState::LOW, PwmPhaseState::OFF, PwmPhaseState::HIGH},
    /* 7 (111) */ {PwmPhaseState::OFF, PwmPhaseState::OFF, PwmPhaseState::OFF} /* invalid */
};

static constexpr CommutationState reverse_commutation_table[8] = {
    /* 0 (000) */ {PwmPhaseState::OFF, PwmPhaseState::OFF, PwmPhaseState::OFF}, /* invalid */
    /* 1 (001) */ {PwmPhaseState::LOW, PwmPhaseState::OFF, PwmPhaseState::HIGH},
    /* 2 (010) */ {PwmPhaseState::HIGH, PwmPhaseState::LOW, PwmPhaseState::OFF},
    /* 3 (011) */ {PwmPhaseState::OFF, PwmPhaseState::LOW, PwmPhaseState::HIGH},
    /* 4 (100) */ {PwmPhaseState::OFF, PwmPhaseState::HIGH, PwmPhaseState::LOW},
    /* 5 (101) */ {PwmPhaseState::LOW, PwmPhaseState::HIGH, PwmPhaseState::OFF},
    /* 6 (110) */ {PwmPhaseState::HIGH, PwmPhaseState::OFF, PwmPhaseState::LOW},
    /* 7 (111) */ {PwmPhaseState::OFF, PwmPhaseState::OFF, PwmPhaseState::OFF} /* invalid */
};

enum class MotorState { FAULT, NORMAL };

class Motor {
 public:
  uint8_t current_invalid = 5;

  static constexpr uint8_t hall_states_per_electrical_revolution = 6;
  static constexpr uint8_t pole_pairs = 5;
  static constexpr float inv_100 = 0.01f;

  //
  static constexpr uint32_t slow_control_step_rate_us = 1000;

  bool update_commutation = false;

  // Hall
  uint16_t hall_dt_us = 0;
  uint8_t hall_state = 0;
  uint8_t last_hall_state = 0xFF;
  CommutationState next_hall_step;

  // Speed
  bool forward_direction = true;
  float current_duty = 2.0f;             // Starts with this
  volatile int32_t g_speed_mrad_s = 0;   // speed in milli-rad/s (i.e. rad/s * 1000)
  volatile float g_target_speed = 50.f;  // rad/s -- 0 at start

  // Current, Voltage
  volatile uint16_t g_adc_current_raw = 0;
  volatile uint16_t g_adc_voltage_raw = 0;
  /* 0 = expecting voltage (CH3, lower channel#), 1 = expecting current (CH4) */
  volatile uint8_t s_adc_seq_rank = 0;

  // Encoder
  volatile uint16_t enc_last_cnt = 0;

  PidController speed_controller;

  void Init(void);
  void EnterFault(void);
  void ForceOutputsOff(void);

  inline void ControlStep() {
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

  inline void SetDutyPercent(float percent) {
    if (percent < 0.0f) percent = 0.0f;
    if (percent > MotorConstants::max_duty) percent = MotorConstants::max_duty;  // For safety
    current_duty_frac = (uint16_t)((percent * inv_100) * (float)TIM1->ARR);
  }

  // Fault
  MotorFault fault_type = MotorFault::NONE;

  // State
  MotorState motor_state = MotorState::NORMAL;

  volatile bool received_command = false;
  int32_t current_speed = 0;
  int current_size = -1;
  static uint8_t rx_dma_buffer[MotorComm::msg_size];

  float final_duty = 2.f;
  float duty_setpoint = 0.f;

 private:
  void LoggingStep();
  void ResetState();

  // Forward: 1 5 4 6 2 3. Backward: 3 2 6 4 5 1
  static constexpr uint8_t kAdjacent[8] = {0, 5, 3, 1, 6, 4, 2, 0};
  static constexpr uint8_t kBack[8] = {0, 3, 6, 2, 5, 1, 4, 0};

  inline void HallStep() {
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

  inline void UpdateCommutation(uint8_t hall_state_) {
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

  inline uint32_t PhaseCcerBits(uint32_t idx, PwmPhaseState state) {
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

  inline void RestartFromStop() {
    uint8_t h = (uint8_t)(GPIOA->IDR & 0x07);
    if (h != 0 && h != 7) {
      last_hall_state = 0xFF;  // force UpdateCommutation to treat as fresh
      UpdateCommutation(h);
      last_hall_state = h;
    }
  }
  inline void SpeedStep() {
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

  inline void SlowControlStep() {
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

  inline void ReceiveCommandStep() {
    // UART_PRINTF("recv\r\n");
    static uint16_t rxTail = 0;
    static uint16_t i = 0;
    int prev = duty_setpoint;

    if (!received_command) return;
    received_command = false;

    // Read the command
    uint16_t head = current_size;
    while (rxTail != head) {
      if (((head - rxTail + 64) % 64) >= sizeof(int32_t)) {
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

  inline void RecoverFault() {
    // 3. Reset state
    ResetState();
    LoggingStep();
  };

  uint16_t t_start;
  uint16_t current_duty_frac = 0;
  uint16_t hall_change;
};

extern Motor motor;

void UartRxPollTest();

#endif  // BLDC_MOTOR_H