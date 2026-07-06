#include "Motor.h"

#include <cmath>

#include "OmniKinematics.h"
#include "SystemConstants.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void Motor::Init() {
  // initialization logic for the motor
}

void Motor::SetBodyVelocity(float vx, float vy, float w) {
  ChassisVelocity target = {vx, vy, w};

  // Standard 4-wheel omni configuration
  static std::array<WheelConfig, SystemConstants::num_wheels> wheel_configs = {
      {{0.2, 0.0, M_PI / 2.0, 0.05},
       {0.2, M_PI / 2.0, M_PI, 0.05},
       {0.2, M_PI, 3.0 * M_PI / 2.0, 0.05},
       {0.2, 3.0 * M_PI / 2.0, 0.0, 0.05}}};

  static OmniKinematics kin(wheel_configs, 100.0);

  std::array<double, SystemConstants::num_wheels> wheel_vels = kin.ChassisToWheels(target, true);

  // send wheel speedss
  for (int i = 0; i < SystemConstants::num_wheels; ++i) {
    SendWheelSpeed(i + 1, wheel_vels[i]);
  }
}

void Motor::GetEncoderData(float* encoder_outputs) {
  // Read encoder data
}

void Motor::StopAll() {
  for (int i = 0; i < SystemConstants::num_wheels; ++i) {
    SendWheelSpeed(i + 1, 0.0f);
  }
}

void Motor::SendWheelSpeed(int wheel_id, float speed) {
  // hardware logic
}
