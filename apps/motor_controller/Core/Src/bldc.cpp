#include "bldc.h"

#include <stdio.h>

#include "DmaUart.h"
#include "adc.h"
#include "main.h"
#include "math.h"
#include "pid_controller.h"
#include "stdbool.h"
#include "tim.h"

#define PI 3.141592

bool update_commutation = false;

// For speed calculation
// #define ENCODER_COUNTS_PER_REV 23040L  // CPR * 6 * 3
// #define SPEED_LOOP_PERIOD_US 1000L     /* TIM14 tick period, in microseconds */
// #define MRAD_PER_RAD 1000L
// 360
// #define ENCODER_COUNTS_PER_REV 23040L  // CPR * 16 * 4
// speed (rad/s) = ((delta / 23040) * (2pi ))  / 0.001

// speed (mrad / s) = speed (rad/s) x 1000

// constant = 2pi x 1000 / ( 23040 x 0.001 )
// For fixed points, again multiply by 1000 to get

// for logging -- Starrt

volatile uint8_t hallLogBuf[HALL_LOG_SIZE];
volatile uint8_t hallLogHead = 0;
volatile uint8_t hallLogTail = 0;

volatile uint8_t breakFaultPending = 0;
volatile uint8_t adcFaultPending = 0;

// for logging --- END

//  PHASE_PWM = this phase gets the commanded duty cycle (high side switches,
//              low side is its dead-time complement).

//  PHASE_LOW = this phase's low side is held on (CCR=0, complementary output
//              is high almost the whole period via automatic dead-time).

//  PHASE_OFF = both high and low side off (floating leg).

static const CommStep_t s_commTable[8] = {
    /* 0 (000) */ {PHASE_OFF, PHASE_OFF, PHASE_OFF}, /* invalid */
    /* 1 (001) */ {PHASE_OFF, PHASE_LOW, PHASE_PWM},
    /* 2 (010) */ {PHASE_LOW, PHASE_PWM, PHASE_OFF},
    /* 3 (011) */ {PHASE_LOW, PHASE_OFF, PHASE_PWM},
    /* 4 (100) */ {PHASE_PWM, PHASE_OFF, PHASE_LOW},
    /* 5 (101) */ {PHASE_PWM, PHASE_LOW, PHASE_OFF},
    /* 6 (110) */ {PHASE_OFF, PHASE_PWM, PHASE_LOW},
    /* 7 (111) */ {PHASE_OFF, PHASE_OFF, PHASE_OFF} /* invalid */
};

volatile uint8_t s_fault_active = 0;
static volatile uint16_t s_duty_counts = 0;

volatile uint16_t g_adc_current_raw = 0;
volatile uint16_t g_adc_voltage_raw = 0;
/* 0 = expecting voltage (CH3, lower channel#), 1 = expecting current (CH4) */
volatile uint8_t s_adc_seq_rank = 0;

volatile uint16_t enc_last_cnt;
volatile int32_t g_speed_mrad_s = 0;

PIDController speed_controller;
volatile float g_target_speed = 50.0f;  // rad/s -- 0 at start

void SetPhase(uint32_t channel, PhaseState_t state) {
  if (htim1.Instance != TIM1) {
    char msg1[26];
    int n = snprintf(msg1, sizeof(msg1), "[SetPhase]: Failed\r\n");
    DMA_UART_Send((uint8_t*)msg1, (uint16_t)n);
    return;
  }

  switch (state) {
    case PHASE_PWM:
      HAL_TIM_PWM_Start(&htim1, channel);
      HAL_TIMEx_PWMN_Start(&htim1, channel);
      __HAL_TIM_SET_COMPARE(&htim1, channel, s_duty_counts);
      break;
    case PHASE_LOW:
      HAL_TIM_PWM_Start(&htim1, channel);
      HAL_TIMEx_PWMN_Start(&htim1, channel);
      __HAL_TIM_SET_COMPARE(&htim1, channel, 0);
      break;
    case PHASE_OFF:
    default:
      HAL_TIM_PWM_Stop(&htim1, channel);
      HAL_TIMEx_PWMN_Stop(&htim1, channel);
      break;
  }
}

void ForceOutputsOff(void) {
  SetPhase(TIM_CHANNEL_1, PHASE_OFF);
  SetPhase(TIM_CHANNEL_2, PHASE_OFF);
  SetPhase(TIM_CHANNEL_3, PHASE_OFF);
}

void EnterFault(void) {
  speed_controller.out = 0.0f;
  speed_controller.integrator = 0.0f;

  /* Software-forced break: clear MOE immediately regardless of cause. */
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  ForceOutputsOff();
  s_fault_active = 1;
}

void BLDC_UpdateCommutation(void) {
  if (s_fault_active) {
    return;
  }

  uint8_t h1 = (HAL_GPIO_ReadPin(HallA_GPIO_Port, HallA_Pin) == GPIO_PIN_SET) ? 1 : 0;
  uint8_t h2 = (HAL_GPIO_ReadPin(HallB_GPIO_Port, HallB_Pin) == GPIO_PIN_SET) ? 1 : 0;
  uint8_t h3 = (HAL_GPIO_ReadPin(HallC_GPIO_Port, HallC_Pin) == GPIO_PIN_SET) ? 1 : 0;
  uint8_t sector = (h1 << 2) | (h2 << 1) | h3;  // Order: 1, 5, 4, 6, 2, 3

  // logging
  uint8_t next = (hallLogTail + 1) % HALL_LOG_SIZE;
  if (next != hallLogHead) {
    hallLogBuf[hallLogTail] = sector;
    hallLogTail = next;
  }

  if (sector == 0 || sector == 7) {
    //  Invalid Hall pattern
    EnterFault();
    return;
  }

  const CommStep_t* step = &s_commTable[sector];
  SetPhase(TIM_CHANNEL_1, step->a);
  SetPhase(TIM_CHANNEL_2, step->b);
  SetPhase(TIM_CHANNEL_3, step->c);
}

void BLDC_SetDutyPercent(float percent) {
  if (percent < 0.0f) percent = 0.0f;
  if (percent > 80.0f) percent = 80.0f;  // For safety

  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
  s_duty_counts = (uint16_t)((percent / 100.0f) * (float)arr);
}

uint8_t BLDC_IsFaulted(void) { return s_fault_active; }

void BLDC_ClearFault(void) {
  s_fault_active = 0;
  __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
  TIM1->BDTR |= TIM_BDTR_MOE;
  BLDC_UpdateCommutation(); /* resync to wherever the rotor is now */
}

void BLDC_Init(void) {
  s_fault_active = 0;

  // Set the OC Threshold values by setting the value of STBY1 and STBY2.
  HAL_GPIO_WritePin(STBY_1_GPIO_Port, STBY_1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(STBY_2_GPIO_Port, STBY_2_Pin, GPIO_PIN_SET);

  // TODO: Look into OC_SEL
  HAL_GPIO_WritePin(OC_SEL_GPIO_Port, OC_SEL_Pin, GPIO_PIN_SET);
  BLDC_SetDutyPercent(5.0f); /* fixed open-loop test speed - adjust as needed */
  /*
    5%      250
    10%     500
    15%     
    20%     1000
  */

  // start the three hall sensors
  HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1);
  HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_2);
  HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_3);

  // start the encoder
  // HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  // enc_last_cnt = __HAL_TIM_GET_COUNTER(&htim3);

  // PID speed control
  // TODO: FIX THESE GAINS BY TESTING
  // speed_controller.Kp = 0.2f;
  // speed_controller.Ki = speed_controller.Kp / 10.0f;
  // speed_controller.T = 0.001f;  // since our speed control loop is 1KHz
  // speed_controller.limMin = 0.0f;
  // speed_controller.limMax = 0.0f;  // start at 0 so ramp begins from 0 speed.
  // PIDController_Init(&speed_controller);

  // start the speed loop  --- 1KHz
  // HAL_TIM_Base_Start_IT(&htim14);

  // read the value of current and voltage
  s_adc_seq_rank = 0;
  // HAL_ADC_Start_IT(&hadc);

  // Automatic o  utput disabled we enable the timer output expicitly
  TIM1->BDTR |= TIM_BDTR_MOE;
  // __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);  // add this line

  BLDC_UpdateCommutation();  // align outputs to current rotor position before spinning
}