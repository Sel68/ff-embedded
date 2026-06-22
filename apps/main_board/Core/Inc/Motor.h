#ifndef MOTOR_H
#define MOTOR_H

struct WheelSpeeds {
  float w1, w2, w3, w4;
};

class Motor {
 public:
  void Init();
  void SetBodyVelocity(float vx, float vy, float w);
  void GetEncoderData(float* encoder_outputs);
  void StopAll();  // failsafe

 private:
  WheelSpeeds Kinematics(float vx, float vy, float w);
  void SendWheelSpeed(int wheel_id, float speed);
};

#endif MOTOR_H