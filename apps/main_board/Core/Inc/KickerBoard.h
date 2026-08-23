#ifndef KICKER_BOARD_H
#define KICKER_BOARD_H

#include <stdint.h>

class KickerBoard {
 private:
  uint32_t charge_start_tick_ = 0;
  bool charging_active_ = false;
  static const uint32_t CHARGE_DURATION_MS = 2500;

  uint16_t ReadAdcChannel(uint8_t channel);

 public:
  KickerBoard();
  ~KickerBoard();
  void Reset();

  void Init();

  void Charge();
  void StopCharge();
  bool IsChargeTimeElapsed();

  float GetCapacitorVoltage();
  float GetBoardTemperature();

  // Changed to expect m/s velocity
  void Kick(float target_velocity);
  void Chip(float power);
  bool IsCharged();
};

#endif  // KICKER_BOARD_H