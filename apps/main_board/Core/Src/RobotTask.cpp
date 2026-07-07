#include "TaskManager.h"
#include "Robot.h"

void TaskManager::RobotTask(void* argument) {
  UART_PRINT("[TaskManager::RobotTask]: Started\r\n");
    robot.sensors.Init();

    UART_PRINT("[TaskManager::RobotTask]: Init done\r\n");

    for (;;) {
      UART_PRINT("[TaskManager::RobotTask]: Update\r\n");
      robot.sensors.Update();

      UART_PRINTF("[TaskManager::RobotTask]: Pose theta %0.2f\r\n", robot.sensors.GetTheta());

      osDelay(pdMS_TO_TICKS(100));
    }
}