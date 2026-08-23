#include "Robot.h"
#include "TaskManager.h"

void TaskManager::KickerTask(void* argument) {
  UART_PRINTF("[TaskManager::KickerTask]: Started\r\n");

  bool charging_initiated = false;
  bool was_ready = false;
  float last_charge_val = -1.0f;

  bool kick_initiated = false;
  float last_kick_val = -1.0f;

  uint32_t last_print_tick = 0;
  static const uint32_t VOLTAGE_PRINT_INTERVAL_MS = 250;

  for (;;) {
    RobotCommandMsg cmd = robot.GetCommand();

    // --- Periodic SPI Voltage Read & UART Print ---
    uint32_t current_tick = HAL_GetTick();
    if ((current_tick - last_print_tick) >= VOLTAGE_PRINT_INTERVAL_MS) {
      last_print_tick = current_tick;
      float voltage = robot.GetKickerVoltage();
      float temp = robot.GetKickerTemperature();
      UART_PRINTF("[TaskManager::KickerTask]: Cap Voltage = %0.2f V | Temp = %0.2f C\r\n", voltage,
                  temp);
    }

    // --- chargeVal handling ---
    if (cmd.chargeVal != last_charge_val) {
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

    if (robot.UpdateKickerChargeTimer()) {
      was_ready = false;
    }

    // --- kickVal handling (Mapped to Velocity) ---
    if (cmd.kickVal != last_kick_val) {
      last_kick_val = cmd.kickVal;
    }

    if (cmd.kickVal > 0.0f && !kick_initiated) {
      // Directly maps:
      // 0.2 -> 1.0 m/s
      // 0.4 -> 2.0 m/s
      // 0.6 -> 3.0 m/s
      // 0.8 -> 4.0 m/s
      // 1.0 -> 5.0 m/s
      float target_velocity = cmd.kickVal * 5.0f;

      robot.TriggerKick(target_velocity);
      kick_initiated = true;

    } else if (cmd.kickVal == 0.0f && kick_initiated) {
      kick_initiated = false;
    }

    bool is_ready = robot.IsKickerReady();
    if (charging_initiated && is_ready && !was_ready) {
      was_ready = true;
    }

    osDelay(pdMS_TO_TICKS(50));
  }
}