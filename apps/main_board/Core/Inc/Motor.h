#ifndef ROBOT_MOTORS_H
#define ROBOT_MOTORS_H

class Motor {
 public:
  void Init();
  void SetBodyVelocity(float vx, float vy, float w);
  void GetEncoderData(float* encoder_outputs);
  void StopAll();  // failsafe

 private:
  void SendWheelSpeed(int wheel_id, float speed);
};

#endif // ROBOT_MOTORS_H