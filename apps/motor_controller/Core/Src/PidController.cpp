
#include "PidController.h"

void PidController::Init(float Kp_, float Ki_, float T_, float limMin_, float limMax_) {
  Kp = Kp_;
  Ki = Ki_;
  T = T_;
  limMin = limMin_;
  limMax = limMax_;
  integrator = 0.0f;
  prevError = 0.0f;
  out = 0.0f;
}

float PidController::Update(float setpoint, float measurement) {
  // Error Signal
  float error = setpoint - measurement;

  // Proportional
  float proportional = Kp * error;

  // Integral
  integrator = integrator + 0.5f * Ki * T * (error + prevError);

  // Anti-windup via dynamic integrator clamping
  float limMinInt, limMaxInt;

  // compute integrator limits
  if (limMax > proportional) {
    limMaxInt = limMax - proportional;
  } else {
    limMaxInt = 0.0f;
  }

  if (limMin < proportional) {
    limMinInt = limMin - proportional;
  } else {
    limMinInt = 0.0f;
  }

  // clamp integrator
  if (integrator > limMaxInt) {
    integrator = limMaxInt;
  } else if (integrator < limMinInt) {
    integrator = limMinInt;
  }

  // compute ouptut
  out = proportional + integrator;

  // limit controller output
  if (out > limMax) {
    out = limMax;
  } else if (out < limMin) {
    out = limMin;
  }

  // store error and measurements for later use
  prevError = error;

  // return output
  return out;
}
