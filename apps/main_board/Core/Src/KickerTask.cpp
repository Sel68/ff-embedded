#include "Robot.h"
#include "TaskManager.h"

void TaskManager::KickerTask(void* argument) {
  UART_PRINTF("[TaskManager::KickerTask]: Started\r\n");

  // robot.Init() is now called in Main.cpp before osKernelStart()

  bool charging_initiated = false;
  bool was_ready = false;
  float last_charge_val = -1.0f;

  bool kick_initiated = false;
  float last_kick_val = -1.0f;

  for (;;) {
    RobotCommandMsg cmd = robot.GetCommand();

    // --- chargeVal handling ---
    if (cmd.chargeVal != last_charge_val) {
      UART_PRINTF("[TaskManager::KickerTask]: Received command: chargeVal=%0.3f\r\n",
                  cmd.chargeVal);
      last_charge_val = cmd.chargeVal;
    }

    if (cmd.chargeVal == 1.0f && !charging_initiated) {
      robot.chargeKicker();
      charging_initiated = true;
    } else if (cmd.chargeVal == 0.0f && charging_initiated) {
      robot.stopChargeKicker();
      charging_initiated = false;
      was_ready = false;
    }

    // --- Time-based safety limit evaluation ---
    if (robot.UpdateKickerChargeTimer()) {
      // We intentionally leave charging_initiated = true here.
      // This forces the system to wait until the sender actually sends
      // chargeVal == 0.0f before it is allowed to start a new charge cycle.
      was_ready = false;
      UART_PRINTF("[TaskManager::KickerTask]: 1-second charge complete.\r\n");
    }

    // --- kickVal handling (mirrors chargeVal pattern) ---
    if (cmd.kickVal != last_kick_val) {
      UART_PRINTF("[TaskManager::KickerTask]: Received command: kickVal=%0.3f\r\n", cmd.kickVal);
      last_kick_val = cmd.kickVal;
    }

    // MODIFIED: Now triggers on ANY value greater than 0, and passes that value to TriggerKick
    if (cmd.kickVal > 0.0f && !kick_initiated) {
      UART_PRINTF("[TaskManager::KickerTask]: Kicking with power %0.3f!\r\n", cmd.kickVal);
      robot.TriggerKick(cmd.kickVal);
      kick_initiated = true;  // won't kick again until kickVal goes back to 0.0f
    } else if (cmd.kickVal == 0.0f && kick_initiated) {
      UART_PRINTF(
          "[TaskManager::KickerTask]: Kick reset. Ready to kick again on next K press.\r\n");
      kick_initiated = false;
    }

    bool is_ready = robot.IsKickerReady();
    if (charging_initiated && is_ready && !was_ready) {
      UART_PRINTF("[TaskManager::KickerTask]: Charged and ready\r\n");
      was_ready = true;
    }

    osDelay(pdMS_TO_TICKS(50));
  }
}