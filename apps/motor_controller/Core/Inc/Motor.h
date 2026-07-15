#ifndef BLDC_MOTOR_H
#define BLDC_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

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

static constexpr CommutationState commutation_table[8] = {
    /* 0 (000) */ {PwmPhaseState::OFF, PwmPhaseState::OFF, PwmPhaseState::OFF}, /* invalid */
    /* 1 (001) */ {PwmPhaseState::OFF, PwmPhaseState::LOW, PwmPhaseState::HIGH},
    /* 2 (010) */ {PwmPhaseState::LOW, PwmPhaseState::HIGH, PwmPhaseState::OFF},
    /* 3 (011) */ {PwmPhaseState::LOW, PwmPhaseState::OFF, PwmPhaseState::HIGH},
    /* 4 (100) */ {PwmPhaseState::HIGH, PwmPhaseState::OFF, PwmPhaseState::LOW},
    /* 5 (101) */ {PwmPhaseState::HIGH, PwmPhaseState::LOW, PwmPhaseState::OFF},
    /* 6 (110) */ {PwmPhaseState::OFF, PwmPhaseState::HIGH, PwmPhaseState::LOW},
    /* 7 (111) */ {PwmPhaseState::OFF, PwmPhaseState::OFF, PwmPhaseState::OFF} /* invalid */
};

enum class MotorState { FAULT, NORMAL };

class Motor {
 public:
  static constexpr uint8_t hall_states_per_electrical_revolution = 6;
  static constexpr uint8_t pole_pairs = 5;

  bool system_fault = false;

  static constexpr uint32_t control_step_timeout_us = 400;


  static constexpr float inv_100 = 0.01f;
  bool keep_printing = true;
  bool update_commutation;

  // Duty
  volatile uint16_t s_duty_counts = 0;

  // Hall
  uint32_t hall_dt;
  uint8_t last_hall_state = 0xFF;
  uint32_t last_hall_time = 0;
  CommutationState next_hall_step;

  // Faults
  volatile uint8_t breakFaultPending = 0;
  volatile uint8_t adcFaultPending = 0;
  volatile uint8_t s_fault_active = 0;

  // Speed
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
  void SetDutyPercent(float percent);
  void EnterFault(void);
  void ForceOutputsOff(void);

  void ControlStep();

 private:
  void SetPhase(uint32_t channel, PwmPhaseState state);
  void LoggingStep();
  void HallStep();
  void UpdateCommutation(uint8_t hall_state);
  void StartTimingStep();
  void FinishTimingStep();
  void RecoverFault();

  MotorState motor_state = MotorState::NORMAL;

  uint32_t t_start;
  uint32_t last_dt;
};

extern Motor motor;

#endif  // BLDC_MOTOR_H