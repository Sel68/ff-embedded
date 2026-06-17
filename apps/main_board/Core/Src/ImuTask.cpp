#include "IMU.h"
#include "TaskManager.h"

IMU imu;

void TaskManager::ImuTask(void* argument) {
  imu.Init();
  imu.Calibrate_Gyro();
  imu.tStart = HAL_GetTick();
  while (1) {
    imu.ReadAll();
    osDelay(100);
  }
}