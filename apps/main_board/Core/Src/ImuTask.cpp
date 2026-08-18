#include "IMU.h"
#include "RobotMotors.h"
#include "TaskManager.h"
#include "Timer.h"
#include "Timing.h"

extern bool power_board_flash_status;

void TaskManager::ImuTask(void* argument) {
  while (!TaskManager::spi_task_handle) {
    UART_PRINTF(COLOR_RED "[TaskManager::ImuTask]: RUN SPI TASK\r\n" COLOR_RESET);
    osDelay(pdMS_TO_TICKS(10));
  }
  UART_PRINTF(COLOR_GREEN "[TaskManager::ImuTask]: Start" COLOR_RESET "\r\n");
  robot.imu.Init();

  // TODO: Store and get from flash memory later on
  robot.imu.Calibrate_Gyro();

  int i = 0;

  for (;;) {
    if (robot.imu.IsNewDataAvailable()) {
      robot.imu.ReadAll();
    }

    ++i;
    if (i == 1) {
      i = 0;
      UART_PRINTF("[TaskManager::ImuTask]: Theta %0.2f\r\n", robot.imu.GetYaw());
    }

    // 1 KHz. Tigers do 2 KHz to decrease latency. Internal gyro timing is 1 KHz
    osDelay(pdMS_TO_TICKS(1));
  }
}