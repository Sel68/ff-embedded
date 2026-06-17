#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H

#include <cstring>
#include <string>

#include "FreeRTOS.h"
#include "FreeRTOSConfig.h"
#include "NetworkConfig.h"
// #include "Sx1280.h"
#include "SystemConstants.h"
#include "Timing.h"
#include "Uart.h"
// #include "W5500_conf.h"
#include "cmsis_os.h"
#include "gpio.h"
#include "main.h"
#include "task.h"

struct TaskSize {
  static constexpr int sensor_task_size_bytes = 2048;
  static constexpr int imu_task_size_bytes = 2048;
  static constexpr int mag_task_size_bytes = 2048;
  static constexpr int comm_task_size_bytes = 2048;
};

class TaskManager {
 public:
  TaskManager();
  ~TaskManager();

  void CreateTasks();

  // Task handles
  static TaskHandle_t sensor_task_handle;
  static TaskHandle_t imu_task_handle;
  static TaskHandle_t mag_task_handle;
  static TaskHandle_t comm_task_handle;

 private:
  static void CreateSensorTask();
  static void CreateImuTask();
  static void CreateMagnetometerTask();
  static void CreateCommTask();

  static void SensorTask(void* argument);
  static void ImuTask(void* argument);
  static void MagnetometerTask(void* argument);
  static void CommTask(void* argument);
};

#endif  // TASK_MANAGER_H