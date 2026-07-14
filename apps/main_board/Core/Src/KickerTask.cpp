#include "Robot.h"
#include "TaskManager.h"

void TaskManager::KickerTask(void* argument) {
  UART_PRINTF("[TaskManager::KickerTask]: Started\r\n");

  bool charging_initiated = false;
  bool was_ready = false;
  float last_charge_val = -1.0f;

  for (;;) {
    RobotCommandMsg cmd = robot.GetCommand();

    if (cmd.chargeVal != last_charge_val) {
      UART_PRINTF("[TaskManager::KickerTask]: Received command: chargeVal=%0.3f\r\n",
      cmd.chargeVal); last_charge_val = cmd.chargeVal;
    }

    if (cmd.chargeVal == 1.0f && !charging_initiated) {
      
      robot.Init();
      robot.chargeKicker();
      charging_initiated = true;
      UART_PRINTF("[TaskManager::KickerTask]: Charging kicker...\r\n");
    }
    else if (cmd.chargeVal == 0.0f && charging_initiated) {
      UART_PRINTF("[TaskManager::KickerTask]: Stopping kicker charge...\r\n");
      charging_initiated = false;
      was_ready = false;
    }

    bool is_ready = robot.IsKickerReady();
    if (charging_initiated && is_ready && !was_ready) {
      UART_PRINTF("[TaskManager::KickerTask]: Charged and ready\r\n");
      was_ready = true;
    }

    osDelay(pdMS_TO_TICKS(550));
  }
}
// #include "TaskManager.h"
// #include "Robot.h"

// void TaskManager::KickerTask(void* argument) {
//   UART_PRINT("[TaskManager::KickerTask]: Started\r\n");

//   robot.Init();
//   robot.chargeKicker();

//   for (;;) {
//     if (robot.IsKickerReady()) {
//       UART_PRINT("[TaskManager::KickerTask]: Charged and ready\r\n");
//     }
//     osDelay(pdMS_TO_TICKS(500));
//   }
// }