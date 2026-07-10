#include "IMU.h"
#include "TaskManager.h"
#include "Timer.h"
#include "Timing.h"

int i = 0;

void TaskManager::ImuTask(void* argument) {
  UART_PRINTF(COLOR_GREEN "[TaskManager::ImuTask]: Start" COLOR_RESET "\r\n");
  robot.sensors.imu.Init();

  // TODO: Store and get from flash memory later on
  robot.sensors.imu.Calibrate_Gyro();

  for (;;) {
    if (robot.sensors.imu.IsNewDataAvailable()) {
      robot.sensors.imu.ReadAll();
    }

    ++i;
    if (i == 10) {
      i = 0;
      UART_PRINTF("[TaskManager::ImuTask]: Theta %0.2f\r\n", robot.sensors.GetTheta());
    }

    // 1 KHz. Tigers do 2 KHz to decrease latency. Internal gyro timing is 1 KHz
    osDelay(pdMS_TO_TICKS(1));
  }
}
