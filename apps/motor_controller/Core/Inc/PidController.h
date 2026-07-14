
#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

struct ControllerConstants {

};

class PidController {
 public:
  float Kp;
  float Ki;

  // output limits
  float limMin;
  float limMax;

  // sample time in seconds
  float T;

  // Controller memory
  float integrator;
  float prevError;

  // Controller output
  float out;

  void Init(float Kp, float Ki, float T, float limMin, float limMax);
  float Update(float setpoint, float measurement);

 private:
};

#endif  // PID_CONTROLLER_H