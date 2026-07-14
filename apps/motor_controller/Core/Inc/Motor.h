#ifndef BLDC_MOTOR_H
#define BLDC_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "PidController.h"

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

class Motor {
 public:
  static constexpr float inv_100 = 0.01f;

  volatile bool update_commutation;

  // Duty
  volatile uint16_t s_duty_counts = 0;

  // Hall
  volatile uint32_t hall_dt;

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
  void UpdateCommutation(void);
  void SetDutyPercent(float percent);
  void EnterFault(void);
  void ForceOutputsOff(void);

 private:
  uint8_t HasFault(void);  // UNUSED
  void ClearFault(void);   // UNUSED
  void SetPhase(uint32_t channel, PwmPhaseState state);
};

extern Motor motor;

#endif  // BLDC_MOTOR_H