#ifndef SENSORS_H
#define SENSORS_H

#include "Magnetometer.h"
#include "IMU.h"
#include "ColorSensor.h"

class Sensors {
 public:
  void Init();
  void Update();

  inline float GetTheta() { return theta; }  // theta is already in degrees

  IMU imu;
 private:
  MAG mag;
  ColorSensor color_sensor;

  float x, y, theta;
};

#endif