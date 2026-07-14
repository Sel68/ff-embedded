#include "bldc.h"
#include "main.h"
#include "tim.h"
#include "adc.h"
#include "DmaUart.h"
#include "pid_controller.h"
#include "math.h"
#include "stdbool.h"

#define PI 3.141592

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

#define SPEED_SCALE_MRAD_PER_COUNT 272708L

// for logging -- Starrt

volatile uint8_t hallLogBuf[HALL_LOG_SIZE];
volatile uint8_t hallLogHead = 0;
volatile uint8_t hallLogTail = 0;

volatile uint8_t breakFaultPending = 0;
volatile uint8_t adcFaultPending = 0;

// for logging --- END

typedef enum { PHASE_OFF = 0, PHASE_LOW, PHASE_PWM } PhaseState_t;

typedef struct {
  PhaseState_t a, b, c;
} CommStep_t;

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
static volatile uint8_t s_adc_seq_rank =
    0; /* 0 = expecting voltage (CH3, lower channel#), 1 = expecting current (CH4) */

static volatile uint16_t enc_last_cnt;
volatile int32_t g_speed_mrad_s = 0;

// PID
#define BLDC_MAX_DUTY_PCT 15.0f
#define BLDC_RAMP_TIME_SEC 1.0f
#define BLDC_RAMP_RATE_PCT_S (BLDC_MAX_DUTY_PCT / BLDC_RAMP_TIME_SEC)

static PIDController speed_controller;
volatile float g_target_speed = 50.0f;  // rad/s -- 0 at start

static void SetPhase(uint32_t channel, PhaseState_t state) {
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

static void ForceOutputsOff(void) {
  SetPhase(TIM_CHANNEL_1, PHASE_OFF);
  SetPhase(TIM_CHANNEL_2, PHASE_OFF);
  SetPhase(TIM_CHANNEL_3, PHASE_OFF);
}

static void EnterFault(void) {
  speed_controller.out = 0.0f;
  speed_controller.integrator = 0.0f;

  /* Software-forced break: clear MOE immediately regardless of cause. */
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  ForceOutputsOff();
  s_fault_active = 1;
}

static void BLDC_UpdateCommutation(void) {
  if (s_fault_active) {
    return;
  }

  uint8_t h1 = (HAL_GPIO_ReadPin(HallA_GPIO_Port, HallA_Pin) == GPIO_PIN_SET) ? 1 : 0;
  uint8_t h2 = (HAL_GPIO_ReadPin(HallB_GPIO_Port, HallB_Pin) == GPIO_PIN_SET) ? 1 : 0;
  uint8_t h3 = (HAL_GPIO_ReadPin(HallC_GPIO_Port, HallC_Pin) == GPIO_PIN_SET) ? 1 : 0;
  uint8_t sector = (h1 << 2) | (h2 << 1) | h3;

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
  if (percent > 100.0f) percent = 100.0f;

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
  //   BLDC_SetDutyPercent(5.0f); /* fixed open-loop test speed - adjust as needed */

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
  HAL_ADC_Start_IT(&hadc);

  // Automatic output disabled we enable the timer output expicitly
  TIM1->BDTR |= TIM_BDTR_MOE;
  // __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);  // add this line

  BLDC_UpdateCommutation();  // align outputs to current rotor position before spinning
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance == TIM2) {
    BLDC_UpdateCommutation();
  }
}

// TIM1 Break event - hardware has already forced MOE=0 by the time this
// ISR runs (that's the whole point of a hardware break input). This is
//  just software becoming aware of it.
void HAL_TIMEx_BreakCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance == TIM1) {
    breakFaultPending = 1;  // for logging

    ForceOutputsOff();
    s_fault_active = 1;
  }
}

// ADC analog watchdog on PA4 (current) tripped - this is a software/ISR
// path (STM32F031 has no ADC-watchdog-to-TIM1-break silicon link), so it
// is secondary to the STSPIN32F0A's own hardware OCP->BKIN path, not a
// replacement for it.
void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef* hadc) {
  if (hadc->Instance == ADC1) {
    adcFaultPending = 1;  // for logging
    EnterFault();
  }
}

/* End of each regular conversion. STM32F0 ADC in scan/forward mode
 * converts enabled channels in ascending channel-number order, so with
 * CH3 (voltage) and CH4 (current) both enabled, CH3 completes first each
 * scan regardless of the order you picked them in CubeMX. Verify this on
 * the bench with a known voltage before trusting g_adc_voltage_raw. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
  if (hadc->Instance != ADC1) {
    return;
  }

  uint16_t val = (uint16_t)HAL_ADC_GetValue(hadc);

  if (s_adc_seq_rank == 0) {
    g_adc_voltage_raw = val;
    s_adc_seq_rank = 1;
  } else {
    g_adc_current_raw = val;
    s_adc_seq_rank = 0;
    HAL_ADC_Start_IT(hadc); /* re-arm for the next TIM1-triggered scan */
  }
}

// Speed loop
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance == TIM14) {
    uint16_t enc_current_cnt = TIM3->CNT;
    int16_t delta = (int16_t)(enc_current_cnt - enc_last_cnt);
    enc_last_cnt = enc_current_cnt;
    g_speed_mrad_s = ((int32_t)delta * SPEED_SCALE_MRAD_PER_COUNT) / 1000L;
    float speed_rad_s = (float)g_speed_mrad_s / 1000.0f;

    // rate-limit the PID's output ceiling/floor around its previous output,
    // reusing PIDController's built-in anti-windup clamping
    float max_step = BLDC_RAMP_RATE_PCT_S * speed_controller.T;
    speed_controller.limMax = fminf(BLDC_MAX_DUTY_PCT, speed_controller.out + max_step);
    speed_controller.limMin = fmaxf(0.0f, speed_controller.out - max_step);

    float duty_cmd = PIDController_Update(&speed_controller, g_target_speed, speed_rad_s);
    BLDC_SetDutyPercent(duty_cmd);
  }
}