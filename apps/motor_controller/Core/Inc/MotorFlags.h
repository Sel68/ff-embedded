#ifndef MOTOR_FLAGS_H
#define MOTOR_FLAGS_H

#include "stm32f031x6.h"

/*
  The story so far
  At underflow event, preloaded values for CCRx were written into the CCRx and now they will be
  used this cycle DMA request fires and DMA writes new CCRx values but they will be used in the
  next cycle.






  CCMRx_PHASEn_OFF = OCnPE | OCnM_2 = 100 = Force inactive level = Output is held low regardless of
  CCR CCER_PHASEn_OFF = CCnE = High-side is held low and low-side is disabled entirely

  CCMRx_PHASEn_PWM2 = 111 = PWM mode 2 plus OCxCE (clear on ETRF... irrelevant)... both
  complementary outputs enabled with CCR = 0, high-side is always on and low side off with CCR =
  2000, we never reach CCR, so INACTIVE all the cycle = high-side off, low-side always on with CCR
  = 40. mostly inactive, brief active window


  Timer has a reference signal OCxREF per channel. The high and low outputs are derived from it
  High side = OCxREF, low side = ~OCxREF with dead time inserted

  PWM Mode 1 = OCxREF is active when CNT < CCR
  PWM Mode 2 = OCxREF is active when CNT > CRR

  CCR = 40: High side is on from CNT=0 to CNT=40.
  CCR = 0: CNT < 0 is never true. CNT > CRR is always true. So OxREF is always active. HIGH SIDE
  always on. High Duty CCR = 2000. CNT < 2000 is always true. CNT > 2000 is always false. So OxREF
  is always inactive. LOW SIDE always on.
                                                                                                                                                                                                                            



*/

#define CCMR1_PHASE1_OFF (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2)  // preload enabled, forced low
#define CCER_PHASE1_OFF (TIM_CCER_CC1E)
#define CCMR1_PHASE1_PWM2 \
  (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_0 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1CE)
#define CCER_PHASE1_PWM2 (TIM_CCER_CC1E | TIM_CCER_CC1NE)

#define CCMR1_PHASE2_OFF (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_2)
#define CCER_PHASE2_OFF (TIM_CCER_CC2E)
#define CCMR1_PHASE2_PWM2 \
  (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_0 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2CE)
#define CCER_PHASE2_PWM2 (TIM_CCER_CC2E | TIM_CCER_CC2NE)

#define CCMR2_PHASE3_OFF (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_2)
#define CCER_PHASE3_OFF (TIM_CCER_CC3E)
#define CCMR2_PHASE3_PWM2 \
  (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_0 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3CE)
#define CCER_PHASE3_PWM2 (TIM_CCER_CC3E | TIM_CCER_CC3NE)

#define CCMR1_PHASE1_LOW (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2)
#define CCER_PHASE1_LOW (TIM_CCER_CC1E | TIM_CCER_CC1NE)

#define CCMR1_PHASE2_LOW (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_2)
#define CCER_PHASE2_LOW (TIM_CCER_CC2E | TIM_CCER_CC2NE)

#define CCMR2_PHASE3_LOW (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_2)
#define CCER_PHASE3_LOW (TIM_CCER_CC3E | TIM_CCER_CC3NE)

// Channel 4 is used to trigger ADC
#define CCMR2_PHASE4_PWM2 \
  (TIM_CCMR2_OC4M_0 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4PE)
#define CCER_PHASE4_PWM2 (TIM_CCER_CC4E)

static constexpr uint32_t ccmr_off_channel[3] = {CCMR1_PHASE1_OFF, CCMR1_PHASE2_OFF,
                                                 CCMR2_PHASE3_OFF};
static constexpr uint32_t ccmr_pwm2_channel[3] = {CCMR1_PHASE1_PWM2, CCMR1_PHASE2_PWM2,
                                                  CCMR2_PHASE3_PWM2};
static constexpr uint32_t ccmr_low_channel[3] = {CCMR1_PHASE1_LOW, CCMR1_PHASE2_LOW,
                                                 CCMR2_PHASE3_LOW};

static constexpr uint32_t ccer_off_channel[3] = {CCER_PHASE1_OFF, CCER_PHASE2_OFF,
                                                 CCER_PHASE3_OFF};
static constexpr uint32_t ccer_pwm2_channel[3] = {CCER_PHASE1_PWM2, CCER_PHASE2_PWM2,
                                                  CCER_PHASE3_PWM2};
static constexpr uint32_t ccer_low_channel[3] = {CCER_PHASE1_LOW, CCER_PHASE2_LOW,
                                                 CCER_PHASE3_LOW};

#endif  // MOTOR_FLAGS_H