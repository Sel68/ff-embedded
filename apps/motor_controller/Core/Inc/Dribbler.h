#ifndef HALLEXTI_SLOOP_H
#define HALLEXTI_SLOOP_H

/*
 * Cascaded dribbler SPEED (RPM) control: an outer PI speed loop wraps the existing
 * inner PI current loop. The speed loop's output is the current setpoint (mA) fed
 * to the current loop; the current loop (unchanged) holds whatever current the
 * speed loop asks for and produces the six-step duty.
 *
 * Reuses, UNCHANGED, the hallexti commutation + ISENSE sensing + inner current PI
 * (40 kHz, IN4/PA4 peak sample, EMA k=6, calibrated ~4.3 mA/count, Kp=16/Ki=1).
 * The only change vs lib/hallexti_iloop: the current loop's target is now the live
 * s_cur_setpoint written by the speed loop, instead of a compile-time constant.
 *
 * COMPILE-TIME OPT-IN via HALL_SPIN_EXTI_SLOOP (mutually exclusive with the other
 * bring-up modes). Default OFF.
 */

#include "main.h"

#ifndef HALL_SPIN_EXTI_SLOOP
#define HALL_SPIN_EXTI_SLOOP 0
#endif


/* One-time bring-up: USART1, bridge, ADC + zero-current offset (motor OFF), then
   self-start and spin at the fixed spin-up duty. */
void hallexti_sloop_init(void);

/* Main-loop step: spin-up at fixed duty (~0.75 s), then run the cascade -- outer
   speed PI at 100 Hz sets the current setpoint, inner current PI at 1 kHz holds it.
   Buffers RPM/cps/setpoint/iFilt/duty during the run, then auto-stops + de-energises
   and slow-prints the buffer at ~1 line/s (repeating). */
void hallexti_sloop_task(void);

/* Start the dribbler motor (call when command == 1). Safe to call while already
   running (no-op). Performs self-start kick + enables the cascade. */
void hallexti_sloop_start(void);

/* Stop the dribbler motor (call when command == 0). De-energises the bridge and
   disables commutation. Safe to call while already stopped (no-op). */
void hallexti_sloop_stop(void);

#endif /* HALL_SPIN_EXTI_SLOOP */

