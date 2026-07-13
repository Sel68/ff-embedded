#ifndef BLDC_H
#define BLDC_H

#include <stdint.h>

void BLDC_Init(void);

uint8_t BLDC_IsFaulted(void);

/*
Deliberately clears a latched fault and re-enables outputs.
Call ONLY after confirmed the fault condition is actually gone -
do not call this automatically/unconditionally from a loop.
*/
void BLDC_ClearFault(void);

void BLDC_SetDutyPercent(float percent);

extern volatile uint16_t g_adc_current_raw;
extern volatile uint16_t g_adc_voltage_raw;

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

#endif /* BLDC_H */