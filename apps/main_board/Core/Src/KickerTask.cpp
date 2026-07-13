#include "Robot.h"
#include "TaskManager.h"

void TaskManager::KickerTask(void* argument) {
  UART_PRINTF("[TaskManager::KickerTask]: Started\r\n");

  bool charging_initiated = false;

  for (;;) {
    RobotCommandMsg cmd = robot.GetCommand();
    UART_PRINTF("[TaskManager::KickerTask]: Received command: chargeVal=%0.3f\r\n", cmd.chargeVal);
    if (cmd.chargeVal == 1.0f && !charging_initiated) {
      // robot.chargeKicker();
      charging_initiated = true;
      UART_PRINT("[TaskManager::KickerTask]: Charging kicker...\r\n");
    }

    if (robot.IsKickerReady()) {
      UART_PRINT("[TaskManager::KickerTask]: Charged and ready\r\n");
    }

    osDelay(pdMS_TO_TICKS(500));
  }
}
