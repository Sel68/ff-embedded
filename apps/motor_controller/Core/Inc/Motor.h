#ifndef BLDC_MOTOR_H
#define BLDC_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

// #include <cstring>
// #include <cstring>

#include "MotorConfig.h"
#include "MotorFlags.h"
#include "MotorFlags.h"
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

static constexpr uint8_t encoder_ticks_per_12_degrees = 192;

static constexpr uint16_t encoder_table[8] = {
    0,                                 // INVALID
    0,                                 // 1
    encoder_ticks_per_12_degrees * 4,  // 2
    encoder_ticks_per_12_degrees * 5,  // 3
    encoder_ticks_per_12_degrees * 2,  // 4
    encoder_ticks_per_12_degrees * 1,  // 5
    encoder_ticks_per_12_degrees * 3,  // 6
    0                                  // INVALID
};

static constexpr uint8_t angle_to_reverse_hall_sector[] = {
    1,  // id = 0 means angle is from [0, 12)
    5,  // id = 1 means angle is from [12, 24)
    4,  // id = 2 means angle is from [24, 36)
    6,  // id = 3 means angle is from [36, 48)
    2,  // id = 4 means angle is from [48, 60)
    3,  // id = 5 means angle is from [60, 72)
};

static constexpr uint8_t angle_to_hall_sector[] = {
    1,  // id = 0 means angle is from [0, 12)
    3,  // id = 1 means angle is from [12, 24)
    2,  // id = 2 means angle is from [24, 36)
    6,  // id = 3 means angle is from [36, 48)
    4,  // id = 4 means angle is from [48, 60)
    5,  // id = 5 means angle is from [60, 72)
};

// Index = Hall_GPIO_Port->IDR & 0x07  ==  (PA2 << 2) | (PA1 << 1) | PA0
//         i.e. bit0 = HallA (PA0), bit1 = HallB (PA1), bit2 = HallC (PA2)
// forward: 1, 5, 4, 6, 2, 3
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

struct MotorInfo {
  uint8_t id;
  uint8_t dt;
};

struct MotorInfo {
  uint8_t id;
  uint8_t dt;
};

class Motor {
 public:
  // Timing
  // Timing
  static constexpr uint32_t slow_control_step_rate_us = 1000;
  uint16_t dt = 0;
  uint16_t prev = 0;

  // Fault
  MotorFault fault_type = MotorFault::NONE;
  MotorState motor_state = MotorState::NORMAL;

  // Receive from UART
  uint8_t motor_info[MotorComm::msg_size - 4];
  volatile bool received_command = false;
  volatile uint16_t current_size = -1;
  static uint8_t rx_dma_buffer[MotorComm::msg_size];

  // ADC
  static constexpr uint8_t num_current_samples = 7;
  uint16_t dma_current_data[7];

  // Hall
  uint32_t hall_idle_us = 0;
  uint32_t hall_dt_us = 0;
  volatile uint8_t hall_state = 0;
  uint8_t last_hall_state = 0xFF;
  CommutationState next_hall_step;
  bool update_commutation = false;
  bool update_commutation = false;

  // Speed
  float final_duty = 2.f;
  float duty_setpoint = 0.f;
  float final_duty = 2.f;
  float duty_setpoint = 0.f;
  bool forward_direction = true;
  float current_duty = 2.0f;             // Starts with this
  volatile int32_t g_speed_mrad_s = 0;   // speed in milli-rad/s (i.e. rad/s * 1000)
  volatile float g_target_speed = 50.f;  // rad/s -- 0 at start
  PidController speed_controller;
  volatile uint16_t ccr_shadow[3];  // CCR1, CCR2, CCR3
  PidController speed_controller;
  volatile uint16_t ccr_shadow[3];  // CCR1, CCR2, CCR3

  // Current, Voltage
  volatile uint16_t g_adc_current_raw = 0;
  volatile uint16_t g_adc_voltage_raw = 0;
  /* 0 = expecting voltage (CH3, lower channel#), 1 = expecting current (CH4) */
  volatile uint8_t s_adc_seq_rank = 0;

  // Encoder
  bool initialize_encoder = true;
  uint16_t initial_encoder = 0;
  volatile uint16_t enc_last_cnt = 0;
  volatile uint16_t encoder_dma_data[8];
  volatile uint16_t encoder_dma_data[8];

  void Init(void);
  void EnterFault(MotorFault fault_type_);
  void ForceOutputsOff(void);
  void ControlStep();
  void SetDutyPercent(float percent);
  void ControlStep();
  void SetDutyPercent(float percent);

 private:
  void LoggingStep();
  void ResetState();
  void HallStep(uint16_t dt);
  void UpdateCommutation(uint8_t hall_state_);
  void ApplyDuty();
  void ApplyPhase(uint8_t idx, PwmPhaseState state, uint32_t& ccmr, uint32_t& ccer);
  void RestartFromStop();
  void SlowControlStep();
  void ReceiveCommandStep();
  void RecoverFault();
  void SpeedStep();
  void SendMotorMessage();
  void CheckStall();
  bool HallValid(uint8_t sector);
  uint8_t PredictHallUsingEncoder(uint16_t encoder);

  uint16_t t_start;
  uint16_t current_duty_frac = 0;
  uint16_t hall_change;
};

extern Motor motor;

void UartRxPollTest();

#endif  // BLDC_MOTOR_H