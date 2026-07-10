#include "Sensors.h"

void Sensors::Init() {
  // 1. IMU
  imu.Init();
  imu.Calibrate_Gyro();

  // 2. Mag
  // mag.WhoAmI();
  // mag.Init();
  // mag.Calibrate(30000);  // 30 seconds, rotate through all orientations

  // Seed Kalman from first real reading
  // position.Init();

  // 3. Color Sensor
  // color_sensor.Init();
}

void Sensors::Update() {
  // 1. IMU
  theta = imu.ReadAll();

  // 2. Mag
  // mag.ReadMag();

  // 3. Color sensor
  // color_sensor.ReadAll();
}