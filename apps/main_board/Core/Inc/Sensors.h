#ifndef SENSORS_H
#define SENSORS_H

#include "Magnetometer.h"
#include "IMU.h"

struct SensorData {
  float ax, ay, az;  // accel
  float gx, gy, gz;  // gyro
  float mx, my, mz;  // magnetometer
};

class Sensors {
 public:
  void Init();  // call to IMU, Magneto libs
  void Update();
  SensorData GetRawData();
  float GetHeading();
};

#endif