#ifndef BLDC_H
#define BLDC_H

#include <stdint.h>
#include <stdbool.h>
#include "pid_controller.h"

#define SPEED_SCALE_MRAD_PER_COUNT 272708L
// PID
#define BLDC_MAX_DUTY_PCT 15.0f
#define BLDC_RAMP_TIME_SEC 1.0f
#define BLDC_RAMP_RATE_PCT_S (BLDC_MAX_DUTY_PCT / BLDC_RAMP_TIME_SEC)

typedef enum { PHASE_OFF = 0, PHASE_LOW, PHASE_PWM } PhaseState_t;

typedef struct {
  PhaseState_t a, b, c;
} CommStep_t;

void BLDC_Init(void);
void EnterFault(void);
void ForceOutputsOff(void);
void SetPhase(uint32_t channel, PhaseState_t state);

uint8_t BLDC_IsFaulted(void);

extern PIDController speed_controller;

extern volatile uint32_t hall_dt;

/*
Deliberately clears a latched fault and re-enables outputs.
Call ONLY after confirmed the fault condition is actually gone -
do not call this automatically/unconditionally from a loop.
*/
void BLDC_ClearFault(void);

void BLDC_UpdateCommutation(void);
void BLDC_SetDutyPercent(float percent);

extern volatile uint16_t g_adc_current_raw;
extern volatile uint16_t g_adc_voltage_raw;

extern bool update_commutation;

// For logging
#define HALL_LOG_SIZE 16

extern volatile uint8_t hallLogBuf[HALL_LOG_SIZE];
extern volatile uint8_t hallLogHead;
extern volatile uint8_t hallLogTail;

#define FAULT_LOG_SIZE 4

extern volatile uint8_t breakFaultPending;
extern volatile uint8_t adcFaultPending;
extern volatile uint8_t s_fault_active;
extern volatile int32_t g_speed_mrad_s;  // speed in milli-rad/s (i.e. rad/s * 1000)
extern volatile float g_target_speed;  // rad/s -- 0 at start

extern volatile uint16_t g_adc_current_raw;
extern volatile uint16_t g_adc_voltage_raw;
extern volatile uint8_t s_adc_seq_rank;

extern volatile uint16_t enc_last_cnt;

#endif /* BLDC_H */