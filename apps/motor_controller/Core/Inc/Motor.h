#ifndef BLDC_MOTOR_H
#define BLDC_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include <string>

#include "MotorFaults.h"
#include "PidController.h"
#include "SystemTime.h"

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
  uint32_t hall_dt = 0;
  uint8_t hall_state = 0;
  uint8_t last_hall_state = 0xFF;
  CommutationState next_hall_step;

  // Speed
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
  void ControlStep();

  uint32_t PhaseCcerBits(uint32_t channel, PwmPhaseState state);

  // Fault
  MotorFault fault_type = MotorFault::NONE;

  // State
  MotorState motor_state = MotorState::NORMAL;

 private:
  void SetPhase(uint32_t channel, PwmPhaseState state);
  void LoggingStep();
  void HallStep();
  void UpdateCommutation(uint8_t hall_state);
  void RecoverFault();
  void SlowControlStep();
  void SetDutyPercent(float percent);
  void SpeedStep();

  uint16_t t_start;

  float current_duty_frac = 0.f;
};

extern Motor motor;

#endif  // BLDC_MOTOR_H