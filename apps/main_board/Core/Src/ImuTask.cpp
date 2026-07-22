#include "IMU.h"
#include "Motor.h"
#include "TaskManager.h"
#include "Timer.h"
#include "Timing.h"

extern bool power_board_flash_status;
SemaphoreHandle_t motor_tx_done_sem;

void TaskManager::ImuTask(void* argument) {
  while (!TaskManager::spi_task_handle) {
    UART_PRINTF(COLOR_RED "[TaskManager::ImuTask]: RUN SPI TASK\r\n" COLOR_RESET);
    osDelay(pdMS_TO_TICKS(10));
  }
  UART_PRINTF(COLOR_GREEN "[TaskManager::ImuTask]: Start" COLOR_RESET "\r\n");
  robot.sensors.imu.Init();

  // TODO: Store and get from flash memory later on
  robot.sensors.imu.Calibrate_Gyro();

  int i = 0;

  for (;;) {
    if (robot.sensors.imu.IsNewDataAvailable()) {
      robot.sensors.imu.ReadAll();
    }

    ++i;
    if (i == 1000) {
      i = 0;
      UART_PRINTF("[TaskManager::ImuTask]: Theta %0.2f\r\n", robot.sensors.GetTheta());

      // Suppose we receive command every 1 second
      // RobotCommandMsg msg;
      // msg.vx = 0;
      // msg.vy = 2;
      // msg.w = 0;
      // robot.ReceiveCommand(msg);
    }

    // 1 KHz. Tigers do 2 KHz to decrease latency. Internal gyro timing is 1 KHz
    osDelay(pdMS_TO_TICKS(1));
  }
}