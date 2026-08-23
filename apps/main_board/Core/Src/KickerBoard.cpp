#include "KickerBoard.h"
#include "main.h"
#include "TaskManager.h"
#include "spi.h"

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

KickerBoard::KickerBoard() {}

void KickerBoard::Reset() {
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);
  HAL_TIM_PWM_Stop(&htim13, TIM_CHANNEL_1);
  HAL_TIM_PWM_Stop(&htim14, TIM_CHANNEL_1);
}

void KickerBoard::Init() { Reset(); }

KickerBoard::~KickerBoard() { Reset(); }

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

uint16_t KickerBoard::ReadAdcChannel(uint8_t channel) {
  uint16_t tx_data = 0x0000;
  uint16_t rx_data = 0x0000;

  if (channel == 2) {
    tx_data = 0x0800;
  } else {
    tx_data = 0x0000;
  }

  HAL_GPIO_WritePin(KICK_CS_GPIO_Port, KICK_CS_Pin, GPIO_PIN_RESET);
  HAL_SPI_TransmitReceive(&hspi2, (uint8_t*)&tx_data, (uint8_t*)&rx_data, 1, HAL_MAX_DELAY);
  HAL_GPIO_WritePin(KICK_CS_GPIO_Port, KICK_CS_Pin, GPIO_PIN_SET);

  for (int i = 0; i < 20; i++) {
    __NOP();
  }

  HAL_GPIO_WritePin(KICK_CS_GPIO_Port, KICK_CS_Pin, GPIO_PIN_RESET);
  HAL_SPI_TransmitReceive(&hspi2, (uint8_t*)&tx_data, (uint8_t*)&rx_data, 1, HAL_MAX_DELAY);
  HAL_GPIO_WritePin(KICK_CS_GPIO_Port, KICK_CS_Pin, GPIO_PIN_SET);

  return (rx_data & 0x0FFF);
}