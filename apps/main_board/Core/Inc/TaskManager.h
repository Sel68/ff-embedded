#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H

#include <cstring>
#include <string>

#include "Timer.h"
#include "FreeRTOS.h"
#include "FreeRTOSConfig.h"
#include "NetworkConfig.h"
#include "RadioMsg.h"
#include "Sx1280.h"
#include "SystemConstants.h"
#include "Timing.h"
#include "Uart.h"
// #include "W5500_conf.h"
#include "cmsis_os.h"
#include "gpio.h"
#include "main.h"
#include "semphr.h"
#include "task.h"
#include "UartDMA.h"

struct TaskSize {
  static constexpr int sensor_task_size_bytes = 2048;
  static constexpr int imu_task_size_bytes = 2048;
  static constexpr int mag_task_size_bytes = 2048;
  static constexpr int fusion_task_size_bytes = 2048;
  static constexpr int comm_task_size_bytes = 3072;
  static constexpr int comm_interrupt_task_size_bytes = 3072;
  static constexpr int uart_task_bytes = 512;
  static constexpr int default_task_bytes = 256;
};

class TaskManager {
 public:
  TaskManager();
  ~TaskManager();

  void CreateTasks();

  // Task handles
  static TaskHandle_t sensor_task_handle;
  static TaskHandle_t position_task_handle;
  static TaskHandle_t comm_task_handle;
  static TaskHandle_t comm_interrupt_task_handle;
  static TaskHandle_t uart_task_handle;
  static TaskHandle_t default_task_handle;

 private:
  static void CreateSensorTask();
  static void CreatePositionTask();
  static void CreateCommTask();
  static void CreateCommInterruptTask();
  static void CreateUartTask();
  static void CreateDefaultTask();

  static void SensorTask(void* argument);
  static void PositionTask(void* argument);
  static void CommTask(void* argument);
  static void CommInterruptTask(void* argument);
  static void UART_TX_Task(void* argument);
  static void DefaultTask(void* argument);
};

#endif  // TASK_MANAGER_H