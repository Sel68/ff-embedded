#include "KickerBoard.h"
#include "main.h"
#include "TaskManager.h"
#include "Timing.h"
#include "main.h"  // For GPIO definitions and HAL functions
#include "spi.h"

static const uint32_t TIMER_TICK_US = 1;      // 1 tick = 1us
static const uint32_t MIN_KICK_TIME_MS = 0;   // Set to 0 so the math works perfectly
static const uint32_t MAX_KICK_TIME_MS = 40;  // Full power is 40ms
static const uint32_t MIN_CHIP_TIME_MS = 2;
static const uint32_t MAX_CHIP_TIME_MS = 8;

static TIM_HandleTypeDef htim13;
static TIM_HandleTypeDef htim14;

// ============================================================================
// EMPIRICAL KICK CALIBRATION CURVE
// ============================================================================
// Measured empirically at 180.0V. The algorithm uses linear interpolation
// between these points to map a requested m/s velocity to a base ms duration.
static const float NOMINAL_CALIBRATION_VOLTAGE_V = 180.0f;

struct CalibrationPoint {
  float velocity_mps;
  float duration_ms;
};

static const CalibrationPoint kick_curve[] = {
    {0.0f, 0.0f},   {1.0f, 1.5f},  // Extrapolated estimate
    {2.0f, 2.5f},                  // Extrapolated estimate
    {3.0f, 3.5f},                  // Extrapolated estimate
    {4.35f, 5.0f},                 // EXPERIMENTAL DATA (5ms tests)
    {4.82f, 6.0f},                 // EXPERIMENTAL DATA (6ms tests)
    {5.90f, 12.0f},                // EXPERIMENTAL DATA (12ms tests)
    {6.38f, 15.0f}                 // EXPERIMENTAL DATA (15ms tests)
};

// Hard safety ceiling. Even if voltage is critically low, do not leave
// the IGBT open longer than this to avoid magnetic suck-back and overheating.
static const uint32_t ABSOLUTE_MAX_KICK_MS = 25;
// ============================================================================

// --- Hardware Calibration Constants ---
static const float ADC_VREF = 3.3f;
static const float ADC_MAX_COUNTS = 4095.0f;
static const float CAP_VOLTAGE_DIVIDER_RATIO = 74.5f;
static const float CAP_VOLTAGE_CAL_FACTOR = 0.973958f;
static const float TEMP_SENSOR_OFFSET_VOLTS = 0.400f;
static const float TEMP_SENSOR_VOLTS_PER_C = 0.0195f;
static const float MAX_CAP_VOLTAGE_V = 200.0f;
static const float CAP_VOLTAGE_RESUME_HYSTERESIS_V =
    5.0f;  // don't resume until it drops this far below max

static uint32_t GetAPB1TimerClockHz() {
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
  uint32_t apb1_presc = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE1) >> RCC_D2CFGR_D2PPRE1_Pos;
  if (apb1_presc < 4) {
    return pclk1;
  }
  return pclk1 * 2;
}

// Configures a TIMx channel 1 for One-Pulse Mode PWM with a TIMER_TICK_US tick.
static void InitDischargeTimer(TIM_HandleTypeDef* htim, TIM_TypeDef* instance) {
  uint32_t timer_clk_hz = GetAPB1TimerClockHz();
  uint32_t prescaler = (timer_clk_hz / (1000000U / TIMER_TICK_US)) - 1U;

  uint32_t max_period_ms =
      (ABSOLUTE_MAX_KICK_MS > MAX_CHIP_TIME_MS) ? ABSOLUTE_MAX_KICK_MS : MAX_CHIP_TIME_MS;

  htim->Instance = instance;
  htim->Init.Prescaler = prescaler;
  htim->Init.CounterMode = TIM_COUNTERMODE_UP;
  htim->Init.Period = (max_period_ms * 1000U) / TIMER_TICK_US;
  htim->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  HAL_TIM_PWM_Init(htim);

  TIM_ClockConfigTypeDef clk_source = {0};
  clk_source.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  HAL_TIM_ConfigClockSource(htim, &clk_source);

  HAL_TIM_OnePulse_Init(htim, TIM_OPMODE_SINGLE);

  TIM_OC_InitTypeDef oc_config = {0};
  oc_config.OCMode = TIM_OCMODE_PWM1;
  oc_config.Pulse = (max_period_ms * 1000U) / TIMER_TICK_US;
  oc_config.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc_config.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(htim, &oc_config, TIM_CHANNEL_1);
}

KickerBoard::KickerBoard() {}

void KickerBoard::Init() {
  // These are enabled in Clock.cpp
  InitDischargeTimer(&htim14, TIM14);
  InitDischargeTimer(&htim13, TIM13);

  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(KICK_NSS_GPIO_Port, KICK_NSS_Pin, GPIO_PIN_SET);
  HAL_TIM_PWM_Stop(&htim13, TIM_CHANNEL_1);
  HAL_TIM_PWM_Stop(&htim14, TIM_CHANNEL_1);
}

KickerBoard::~KickerBoard() {
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);
  HAL_TIM_PWM_Stop(&htim13, TIM_CHANNEL_1);
  HAL_TIM_PWM_Stop(&htim14, TIM_CHANNEL_1);
}

bool KickerBoard::Charge() {
  float voltage = GetCapacitorVoltage();
  if (voltage >= MAX_CAP_VOLTAGE_V) {
    UART_PRINTF(
        "[KickerBoard]: Charge() refused, cap already at %0.2fV (>= "
        "%0.2fV)\r\n",
        voltage, MAX_CAP_VOLTAGE_V);
    charging_active_ = false;
    return false;  // never assert KICK_CHG_Pin
  }

  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_SET);
  charge_start_tick_ = GetCurrentTimeMs();
  charging_active_ = true;
  return true;
}

void KickerBoard::StopCharge() {
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);
  charging_active_ = false;
}

bool KickerBoard::IsChargeTimeElapsed() {
  if (!charging_active_) return false;

  // Voltage-based cutoff — always takes priority, checked every poll.
  float voltage = GetCapacitorVoltage();
  if (voltage >= MAX_CAP_VOLTAGE_V) {
    UART_PRINTF("[KickerBoard]: Cap voltage %0.2fV reached cutoff, stopping charge\r\n", voltage);
    StopCharge();
    return true;
  }

  const uint32_t now = static_cast<uint32_t>(GetCurrentTimeMs());
  const uint32_t elapsed =
      now - charge_start_tick_;  // unsigned wraparound is well-defined (mod 2^32)

  if (elapsed >= CHARGE_DURATION_MS) {
    StopCharge();
    return true;
  }
  return false;
}

uint16_t KickerBoard::ReadADCChannel(uint8_t channel) {
  uint16_t tx_data = 0x0000;
  uint16_t rx_data = 0x0000;

  if (channel == 2) {
    tx_data = 0x0800;
  } else {
    tx_data = 0x0000;
  }

  HAL_GPIO_WritePin(KICK_NSS_GPIO_Port, KICK_NSS_Pin, GPIO_PIN_RESET);
  HAL_SPI_TransmitReceive(&hspi2, (uint8_t*)&tx_data, (uint8_t*)&rx_data, 1, HAL_MAX_DELAY);
  HAL_GPIO_WritePin(KICK_NSS_GPIO_Port, KICK_NSS_Pin, GPIO_PIN_SET);

  for (int i = 0; i < 20; i++) {
    __NOP();
  }

  HAL_GPIO_WritePin(KICK_NSS_GPIO_Port, KICK_NSS_Pin, GPIO_PIN_RESET);
  HAL_SPI_TransmitReceive(&hspi2, (uint8_t*)&tx_data, (uint8_t*)&rx_data, 1, HAL_MAX_DELAY);
  HAL_GPIO_WritePin(KICK_NSS_GPIO_Port, KICK_NSS_Pin, GPIO_PIN_SET);

  return (rx_data & 0x0FFF);
}

float KickerBoard::GetCapacitorVoltage() {
  uint16_t raw_adc = ReadADCChannel(2);
  float pin_voltage = ((float)raw_adc / ADC_MAX_COUNTS) * ADC_VREF;
  float cap_voltage = pin_voltage * CAP_VOLTAGE_DIVIDER_RATIO * CAP_VOLTAGE_CAL_FACTOR;
  return cap_voltage;
}

float KickerBoard::GetBoardTemperature() {
  uint16_t raw_adc = ReadADCChannel(1);
  float pin_voltage = ((float)raw_adc / ADC_MAX_COUNTS) * ADC_VREF;
  float temp_c = (pin_voltage - TEMP_SENSOR_OFFSET_VOLTS) / TEMP_SENSOR_VOLTS_PER_C;
  return temp_c;
}

bool KickerBoard::IsCharged() {
  return HAL_GPIO_ReadPin(KICK_DONE_GPIO_Port, KICK_DONE_Pin) == GPIO_PIN_SET;
}

static void FireDischargePulse(TIM_HandleTypeDef* htim, uint32_t duration_ms) {
  if (duration_ms > MAX_KICK_TIME_MS) {
    UART_PRINTF("[FireDischargePulse]: duration_ms=%lu exceeds max=%lu, clamping\r\n", duration_ms,
                (uint32_t)MAX_KICK_TIME_MS);
    duration_ms = MAX_KICK_TIME_MS;
  }
  uint32_t duration_ticks = (duration_ms * 1000U) / TIMER_TICK_US;
  uint32_t padding_ticks = (10U * 1000U) / TIMER_TICK_US;
  uint32_t arr_ticks = duration_ticks + padding_ticks;

  /* Defensive guard: TIM14 ARR/CCR1 are 16-bit. Not reachable with current
   * MAX_KICK_TIME_MS=40ms, but protects against future constant changes. */
  if (arr_ticks > 0xFFFFU) {
    arr_ticks = 0xFFFFU;
    duration_ticks = (arr_ticks > padding_ticks) ? (arr_ticks - padding_ticks) : 0U;
  }

  __HAL_TIM_SET_AUTORELOAD(htim, arr_ticks);
  __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, duration_ticks);
  // __HAL_TIM_SET_COUNTER(htim, 0);
  htim->Instance->EGR = TIM_EGR_UG;

  HAL_StatusTypeDef status = HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1);
  UART_PRINTF("[FireDischargePulse]: duration_ms=%lu (ticks=%lu)\r\n", duration_ms,
              duration_ticks);

  osDelay(duration_ms + 5);

  HAL_TIM_PWM_Stop(htim, TIM_CHANNEL_1);
}

void KickerBoard::Kick(float target_velocity) {
  if (target_velocity <= 0.0f) return;

  // 1. Read actual capacitor voltage
  float current_voltage = GetCapacitorVoltage();
  if (current_voltage < 10.0f) {
    current_voltage = 10.0f;
  }

  // 2. Base Duration Lookup & Interpolation
  float base_duration_ms = 0.0f;
  int num_points = sizeof(kick_curve) / sizeof(kick_curve[0]);

  if (target_velocity <= kick_curve[0].velocity_mps) {
    base_duration_ms = kick_curve[0].duration_ms;
  } else if (target_velocity >= kick_curve[num_points - 1].velocity_mps) {
    base_duration_ms = kick_curve[num_points - 1].duration_ms;
  } else {
    // Find the segment the target velocity falls into
    for (int i = 0; i < num_points - 1; i++) {
      if (target_velocity >= kick_curve[i].velocity_mps &&
          target_velocity <= kick_curve[i + 1].velocity_mps) {
        float v1 = kick_curve[i].velocity_mps;
        float v2 = kick_curve[i + 1].velocity_mps;
        float d1 = kick_curve[i].duration_ms;
        float d2 = kick_curve[i + 1].duration_ms;

        // Linear interpolation math
        base_duration_ms = d1 + (target_velocity - v1) * ((d2 - d1) / (v2 - v1));
        break;
      }
    }
  }

  // 3. Voltage compensation (Energy = V^2).
  // Dynamically lengthens or shortens the pulse to match the 180V calibration
  // baseline.
  float energy_ratio = (NOMINAL_CALIBRATION_VOLTAGE_V * NOMINAL_CALIBRATION_VOLTAGE_V) /
                       (current_voltage * current_voltage);
  uint32_t final_duration_ms = (uint32_t)(base_duration_ms * energy_ratio);

  // 4. Hard safety ceiling
  if (final_duration_ms > ABSOLUTE_MAX_KICK_MS) {
    final_duration_ms = ABSOLUTE_MAX_KICK_MS;
  }

  UART_PRINTF("[KickerBoard]: Target: %0.2fm/s, Cap: %0.2fV -> Firing %lu ms\r\n", target_velocity,
              current_voltage, final_duration_ms);

  // 5. Fire the kick
  // SETTING THE CHARGE PIN TO ZERO
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);
  osDelay(1);

  FireDischargePulse(&htim14, final_duration_ms);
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