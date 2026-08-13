#ifndef KICKER_BOARD_H
#define KICKER_BOARD_H

#include <stdint.h>

class KickerBoard {
 private:
  const float TARGET_VOLTAGE = 12.0f;  // TODO: confirm real target voltage with electrical team

  uint32_t charge_start_tick_ = 0;
  bool charging_active_ = false;
  static const uint32_t CHARGE_DURATION_MS = 2500;

 public:
  KickerBoard();  // initialize with MAX_POWER and logging
  ~KickerBoard();

  void Init();

  void Charge();
  void StopCharge();
  bool IsChargeTimeElapsed();
  void Kick(float power);
  void Chip(float power);  // overhead kick like in vids
  bool IsCharged();        // checks against TARGET_VOLTAGE
};

#endif  // KICKER_BOARD_H