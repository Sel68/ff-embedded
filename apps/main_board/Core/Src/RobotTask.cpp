#include "Robot.h"
#include "TaskManager.h"

void TaskManager::RobotTask(void* argument) {
  UART_PRINT("[TaskManager::RobotTask]: Started\r\n");
  // robot.Init();
  // robot.sensors.Init();

  UART_PRINT("[TaskManager::RobotTask]: Init done\r\n");

  for (;;) {
    // robot.sensors.Update();

    // UART_PRINTF("[TaskManager::RobotTask]: Pose theta %0.2f\r\n", robot.sensors.GetTheta());

    osDelay(pdMS_TO_TICKS(10));
  }
}