#ifndef SENSORS_H
#define SENSORS_H

#include "ColorSensor.h"
#include "IMU.h"
#include "Magnetometer.h"

class Sensors {
 public:
  void Init();
  void Update();

  inline float GetTheta() { return imu.GetYaw(); }  // theta is already in degrees

  IMU imu;

 private:
  MAG mag;
  ColorSensor color_sensor;

  float x, y, theta;
};

#endif