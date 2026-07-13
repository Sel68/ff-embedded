#include "KickerBoard.h"
#include "main.h"  // For GPIO definitions and HAL functions

// Kicker configuration constants
static const uint32_t MIN_KICK_TIME_MS = 2;
static const uint32_t MAX_KICK_TIME_MS = 8;
static const uint32_t MIN_CHIP_TIME_MS = 2;
static const uint32_t MAX_CHIP_TIME_MS = 8;

KickerBoard::KickerBoard() {
// }

// void KickerBoard::Init() {
  // Ensure all control pins are in a safe (LOW) state on initialization
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(KICK_DIS1_GPIO_Port, KICK_DIS1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(KICK_DIS2_GPIO_Port, KICK_DIS2_Pin, GPIO_PIN_RESET);
}

KickerBoard::~KickerBoard() {
  // Ensure all control pins are in a safe (LOW) state on destruction
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(KICK_DIS1_GPIO_Port, KICK_DIS1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(KICK_DIS2_GPIO_Port, KICK_DIS2_Pin, GPIO_PIN_RESET);
}

void KickerBoard::Charge() {
  // Enable the boost converter to start charging
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_SET);
}

bool KickerBoard::IsCharged() {
  // The KICK_DONE pin goes HIGH when the target voltage is reached
  return HAL_GPIO_ReadPin(KICK_DONE_GPIO_Port, KICK_DONE_Pin) == GPIO_PIN_SET;
}

void KickerBoard::Kick(float power) {
  // Clamp power between 0.0 and 1.0
  if (power < 0.0f) power = 0.0f;
  if (power > 1.0f) power = 1.0f;

  // Calculate duration in milliseconds
  uint32_t duration_ms =
      MIN_KICK_TIME_MS + (uint32_t)(power * (MAX_KICK_TIME_MS - MIN_KICK_TIME_MS));

  // Stop charging before discharging to protect the boost converter
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);

  // A small delay to ensure the charging circuit has fully disabled
  // before we dump the capacitors (might not be strictly necessary, but safe)
  HAL_Delay(1);

  // Trigger the kick solenoid
  HAL_GPIO_WritePin(KICK_DIS1_GPIO_Port, KICK_DIS1_Pin, GPIO_PIN_SET);

  // Wait for the calculated duration to allow current to flow
  HAL_Delay(duration_ms);

  // Stop the kick
  HAL_GPIO_WritePin(KICK_DIS1_GPIO_Port, KICK_DIS1_Pin, GPIO_PIN_RESET);

  // Resume charging automatically
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_SET);
}

void KickerBoard::Chip(float power) {
  // Clamp power between 0.0 and 1.0
  if (power < 0.0f) power = 0.0f;
  if (power > 1.0f) power = 1.0f;

  // Calculate duration in milliseconds
  uint32_t duration_ms =
      MIN_CHIP_TIME_MS + (uint32_t)(power * (MAX_CHIP_TIME_MS - MIN_CHIP_TIME_MS));

  // Stop charging before discharging to protect the boost converter
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_RESET);

  HAL_Delay(1);

  // Trigger the chip solenoid
  HAL_GPIO_WritePin(KICK_DIS2_GPIO_Port, KICK_DIS2_Pin, GPIO_PIN_SET);

  // Wait for the calculated duration to allow current to flow
  HAL_Delay(duration_ms);

  // Stop the chip
  HAL_GPIO_WritePin(KICK_DIS2_GPIO_Port, KICK_DIS2_Pin, GPIO_PIN_RESET);

  // Resume charging automatically
  HAL_GPIO_WritePin(KICK_CHG_GPIO_Port, KICK_CHG_Pin, GPIO_PIN_SET);
}
