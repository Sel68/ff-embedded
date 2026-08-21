#include "IMU.h"
#include "RobotMotors.h"
#include "TaskManager.h"
#include "Timer.h"
#include "Timing.h"

extern bool power_board_flash_status;

void TaskManager::ImuTask(void* argument) {
  UART_PRINTF(COLOR_GREEN "[TaskManager::ImuTask]: Start" COLOR_RESET "\r\n");
  while (!robot.imu.Init()) {
    UART_PRINTF(COLOR_RED "[TaskManager::ImuTask]: Failed to init IMU" COLOR_RESET "\r\n");
  }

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
      // UART_PRINTF("[TaskManager::ImuTask]: Theta %0.2f\r\n", robot.imu.GetYaw());
    }

    // 1 KHz. Tigers do 2 KHz to decrease latency. Internal gyro timing is 1 KHz
    osDelay(pdMS_TO_TICKS(1));
  }
}