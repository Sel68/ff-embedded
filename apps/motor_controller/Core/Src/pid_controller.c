
#include "pid_controller.h"

void PIDController_Init(PIDController* pid) {
  pid->integrator = 0.0f;
  pid->prevError = 0.0f;

  pid->out = 0.0f;
}

float PIDController_Update(PIDController* pid, float setpoint, float measurement) {
  // Error Signal
  float error = setpoint - measurement;

  // Propotional
  float propotional = pid->Kp * error;

  // Integral
  pid->integrator = pid->integrator + 0.5f * pid->Ki * pid->T * (error + pid->prevError);

  // Anti-windup via dynamic integrator clamping
  float limMinInt, limMaxInt;

  // compute integrator limits
  if (pid->limMax > propotional) {
    limMaxInt = pid->limMax - propotional;
  } else {
    limMaxInt = 0.0f;
  }

  if (pid->limMin < propotional) {
    limMinInt = pid->limMin - propotional;
  } else {
    limMinInt = 0.0f;
  }

  // clamp integrator
  if (pid->integrator > limMaxInt) {
    pid->integrator = limMaxInt;
  }else if (pid->integrator < limMinInt) {
    pid->integrator = limMinInt;
  }

  // compute ouptut
  pid->out = propotional + pid->integrator;

  // limit controller output
  if (pid->out > pid->limMax) {
    pid->out = pid->limMax;
  }else if (pid->out < pid->limMin) {
    pid->out = pid->limMin;
  }

  // store error and measurements for later use
  pid->prevError = error;

  // return output
  return pid->out;
}
