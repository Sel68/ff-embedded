#ifndef SENSORS_H
#define SENSORS_H

#include "ColorSensor.h"
#include "IMU.h"
#include "Magnetometer.h"
#include "IrSensor.h"

class Sensors {
 public:
  void Init();
  void Update();

  inline float GetTheta() { return imu.GetYaw(); }  // theta is already in degrees

  IMU imu;
  IrSensor ir_sensor;

 private:
  MAG mag;
  ColorSensor color_sensor;

  float x, y, theta;
};

#endif