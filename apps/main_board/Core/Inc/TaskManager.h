#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H

#include <cstring>
#include <string>

#include "FreeRTOS.h"
#include "FreeRTOSConfig.h"
#include "IMU.h"
#include "MotorConfig.h"
#include "NetworkConfig.h"
#include "Peripherals.h"
#include "Radio.h"
#include "RadioMsg.h"
#include "Robot.h"
#include "Sx1280.h"
#include "Sx1280Port.h"
#include "SystemConstants.h"
#include "Timer.h"
#include "Timing.h"
#include "Uart.h"
#include "UartDMA.h"
#include "cmsis_os.h"
#include "main.h"
#include "semphr.h"
#include "task.h"

class Robot;

extern Robot robot;

struct TaskSize {
  static constexpr int sensor_task_size_bytes = 2048;
  static constexpr int imu_task_size_bytes = 2048;
  static constexpr int mag_task_size_bytes = 2048;
  static constexpr int fusion_task_size_bytes = 2048;
  static constexpr int comm_task_size_bytes = 4096;
  static constexpr int comm_interrupt_task_size_bytes = 3072;
  static constexpr int uart_task_size_bytes = 1024;
  static constexpr int default_task_bytes = 256;
  static constexpr int robot_task_size_bytes = 2048;
  static constexpr int spi_task_size_bytes = 512;
  static constexpr int kicker_task_size_bytes = 2048;
  static constexpr int motor_task_size_bytes = 2048;
  static constexpr int motor_send_task_size_bytes = 3072;
  static constexpr int ir_task_size_bytes = 512;

  // NOTE: Must add your new task here as well
  static constexpr int total_bytes =
      sensor_task_size_bytes + imu_task_size_bytes + mag_task_size_bytes + fusion_task_size_bytes +
      comm_task_size_bytes + comm_interrupt_task_size_bytes + uart_task_size_bytes +
      default_task_bytes + robot_task_size_bytes + spi_task_size_bytes + kicker_task_size_bytes +
      motor_task_size_bytes + motor_send_task_size_bytes + ir_task_size_bytes;
};

// We can call it kernel or OS
class TaskManager {
 public:
  static void CreateTasks();
  static void CreateDatastructures();

  // Task handles
  static TaskHandle_t color_sensor_task_handle;
  static TaskHandle_t position_task_handle;
  static TaskHandle_t comm_task_handle;
  static TaskHandle_t comm_interrupt_task_handle;
  static TaskHandle_t logging_task_handle;
  static TaskHandle_t default_task_handle;
  static TaskHandle_t imu_task_handle;
  static TaskHandle_t robot_task_handle;
  static TaskHandle_t spi_task_handle;
  static TaskHandle_t kicker_task_handle;
  static TaskHandle_t motor_task_handle;
  static TaskHandle_t motor_send_task_handle;
  static TaskHandle_t ir_task_handle;

 private:
  static void VerifyRAMUsage();

  static void CreateColorSensorTask();
  static void CreateCommTask();
  static void CreateCommInterruptTask();
  static void CreateLoggingTask();
  static void CreateDefaultTask();
  static void CreateRobotTask();
  static void CreateImuTask();
  static void CreateSpiTask();
  static void CreateKickerTask();
  static void CreateMotorTask();
  static void CreateMotorSendTask();
  static void CreateIrTask();

  static void ColorSensorTask(void* argument);
  static void CommTask(void* argument);
  static void CommInterruptTask(void* argument);
  static void LoggingTask(void* argument);
  static void DefaultTask(void* argument);
  static void RobotTask(void* argument);
  static void ImuTask(void* argument);
  static void SpiTask(void* argument);
  static void KickerTask(void* argument);
  static void MotorTask(void* argument);
  static void MotorSendTask(void* argument);
  static void IrTask(void* argument);
};

#endif  // TASK_MANAGER_Hbbbb