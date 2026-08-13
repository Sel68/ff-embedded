#include "KickerBoard.h"
#include "main.h"  // For GPIO definitions and HAL functions
#include "TaskManager.h"

static const uint32_t TIMER_TICK_US = 1;      // 1 tick = 1us
static const uint32_t MIN_KICK_TIME_MS = 0;   // Set to 0 so the math works perfectly
static const uint32_t MAX_KICK_TIME_MS = 40;  // Full power is 40ms
static const uint32_t MIN_CHIP_TIME_MS = 2;
static const uint32_t MAX_CHIP_TIME_MS = 8;

static TIM_HandleTypeDef htim13;
static TIM_HandleTypeDef htim14;

static uint32_t GetAPB2TimerClockHz() {
  uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
  uint32_t apb2_presc = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE2) >> RCC_D2CFGR_D2PPRE2_Pos;
  if (apb2_presc < 4) {
    return pclk2;
  }
  return pclk2 * 2;
}

// Configures a TIMx channel 1 for One-Pulse Mode PWM with a TIMER_TICK_US tick.
static void InitDischargeTimer(TIM_HandleTypeDef* htim, TIM_TypeDef* instance) {
  uint32_t timer_clk_hz = GetAPB2TimerClockHz();
  uint32_t prescaler = (timer_clk_hz / (1000000U / TIMER_TICK_US)) - 1U;

  htim->Instance = instance;
  htim->Init.Prescaler = prescaler;
  htim->Init.CounterMode = TIM_COUNTERMODE_UP;
  htim->Init.Period = (MAX_KICK_TIME_MS * 1000U) / TIMER_TICK_US;
  htim->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  HAL_TIM_PWM_Init(htim);

  TIM_ClockConfigTypeDef clk_source = {0};
  clk_source.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  HAL_TIM_ConfigClockSource(htim, &clk_source);

  HAL_TIM_OnePulse_Init(htim, TIM_OPMODE_SINGLE);

  TIM_OC_InitTypeDef oc_config = {0};
  oc_config.OCMode = TIM_OCMODE_PWM1;
  oc_config.Pulse = (MAX_KICK_TIME_MS * 1000U) / TIMER_TICK_US;
  oc_config.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc_config.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(htim, &oc_config, TIM_CHANNEL_1);
}

KickerBoard::KickerBoard() {}

void KickerBoard::Init() {
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  GPIO_InitStruct.Pin = KICK_CHG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(KICK_CHG_GPIO_Port, &GPIO_InitStruct);

  // NOTE: Verify GPIO_AF9_TIM13 / GPIO_AF9_TIM14 against the STM32H7
  // datasheet AF table for your exact part.
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_TIM13_CLK_ENABLE();
  __HAL_RCC_TIM14_CLK_ENABLE();

  GPIO_InitTypeDef af_config = {0};
  af_config.Mode = GPIO_MODE_AF_PP;
  af_config.Pull = GPIO_NOPULL;
  af_config.Speed = GPIO_SPEED_FREQ_HIGH;

  af_config.Pin = KICK_DIS1_Pin;
  af_config.Alternate = GPIO_AF9_TIM14;
  HAL_GPIO_Init(KICK_DIS1_GPIO_Port, &af_config);

  af_config.Pin = KICK_DIS2_Pin;
  af_config.Alternate = GPIO_AF9_TIM13;
  HAL_GPIO_Init(KICK_DIS2_GPIO_Port, &af_config);

  InitDischargeTimer(&htim14, TIM14);
  InitDischargeTimer(&htim13, TIM13);

  GPIO_InitStruct.Pin = KICK_DONE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(KICK_DONE_GPIO_Port, &GPIO_InitStruct);

  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);
  HAL_TIM_PWM_Stop(&htim13, TIM_CHANNEL_1);
  HAL_TIM_PWM_Stop(&htim14, TIM_CHANNEL_1);

#if KICKER_TEST_MODE
  UART_PRINTF(
      "[KickerBoard::Init]: *** TEST MODE ACTIVE: %lums pulses on PF9 (kick) / PF8 (chip) ***\r\n",
      MAX_KICK_TIME_MS);
#endif
}

KickerBoard::~KickerBoard() {
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);
  HAL_TIM_PWM_Stop(&htim13, TIM_CHANNEL_1);
  HAL_TIM_PWM_Stop(&htim14, TIM_CHANNEL_1);
}

void KickerBoard::Charge() {
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_SET);
  charge_start_tick_ = HAL_GetTick();
  charging_active_ = true;
}

void KickerBoard::StopCharge() {
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);
  charging_active_ = false;
}

bool KickerBoard::IsChargeTimeElapsed() {
  if (!charging_active_) return false;
  if ((HAL_GetTick() - charge_start_tick_) >= CHARGE_DURATION_MS) {
    StopCharge();
    return true;
  }
  return false;
}

bool KickerBoard::IsCharged() {
  return HAL_GPIO_ReadPin(KICK_DONE_GPIO_Port, KICK_DONE_Pin) == GPIO_PIN_SET;
}

static void FireDischargePulse(TIM_HandleTypeDef* htim, uint32_t duration_ms) {
  uint32_t duration_ticks = (duration_ms * 1000U) / TIMER_TICK_US;

  __HAL_TIM_SET_AUTORELOAD(htim, duration_ticks);
  __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, duration_ticks);
  __HAL_TIM_SET_COUNTER(htim, 0);

  HAL_StatusTypeDef status = HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1);
  UART_PRINTF("[FireDischargePulse]: start status=%d, duration_ms=%lu\r\n", status, duration_ms);

  osDelay(duration_ms + 2);

  HAL_TIM_PWM_Stop(htim, TIM_CHANNEL_1);
  UART_PRINTF("[FireDischargePulse]: pulse done\r\n");
}

void KickerBoard::Kick(float power) {
  if (power < 0.0f) power = 0.0f;
  if (power > 1.0f) power = 1.0f;

  // MODIFIED: Using quadratic curve (power * power) to accurately map the percentages
  // 0.5 * 0.5 = 0.25 (25% of 40ms = 10ms)
  // 1.0 * 1.0 = 1.00 (100% of 40ms = 40ms)
  uint32_t duration_ms =
      MIN_KICK_TIME_MS + (uint32_t)(power * power * (MAX_KICK_TIME_MS - MIN_KICK_TIME_MS));

  GPIO_PinState prev_charge = HAL_GPIO_ReadPin(KICK_CHG_GPIO_Port, KICK_CHG_Pin);
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);
  osDelay(1);

  FireDischargePulse(&htim14, duration_ms);

  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, prev_charge);
}

void KickerBoard::Chip(float power) {
  if (power < 0.0f) power = 0.0f;
  if (power > 1.0f) power = 1.0f;

  uint32_t duration_ms =
      MIN_CHIP_TIME_MS + (uint32_t)(power * (MAX_CHIP_TIME_MS - MIN_CHIP_TIME_MS));

  GPIO_PinState prev_charge = HAL_GPIO_ReadPin(KICK_CHG_GPIO_Port, KICK_CHG_Pin);
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);
  osDelay(1);

  FireDischargePulse(&htim13, duration_ms);

  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, prev_charge);
}