#ifndef KICKER_BOARD_H
#define KICKER_BOARD_H

#include <stdint.h>

#include <cstdint>

class KickerBoard {
 private:
  uint32_t charge_start_tick_ = 0;
  bool charging_active_ = false;
  static const uint32_t CHARGE_DURATION_MS = 2500;

  uint16_t ReadADCChannel(uint8_t channel);

 public:
  KickerBoard();
  KickerBoard();
  ~KickerBoard();
  void Reset();

  void Init();

  bool Charge();
  void StopCharge();
  bool IsChargeTimeElapsed();

  // ADC
  float GetCapacitorVoltage();
  float GetBoardTemperature();

  void Kick(float target_velocity);
  void Chip(float power);  // overhead kick like in vids
  bool IsCharged();        // checks against TARGET_VOLTAGE
};

#endif  // KICKER_BOARD_H