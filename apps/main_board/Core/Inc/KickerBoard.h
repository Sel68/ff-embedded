#ifndef KICKER_BOARD_H
#define KICKER_BOARD_H

class KickerBoard {
 private:
  const float TARGET_VOLTAGE = 12.0f;  // TODO: confirm real target voltage with electrical team

 public:
  KickerBoard();  // initialize with MAX_POWER and logging
  ~KickerBoard();

  void Init();

  void Charge();
  void StopCharge();
  void Kick(float power);
  void Chip(float power);  // overhead kick like in vids
  bool IsCharged();        // checks against TARGET_VOLTAGE
};

#endif  // KICKER_BOARD_H
