#include "Robot.h"
#include "TaskManager.h"
#include "Timing.h"

void TaskManager::KickerTask(void* argument) {
  UART_PRINTF("[TaskManager::KickerTask]: Started\r\n");

  bool charging_initiated = false;
  bool was_ready = false;
  float last_charge_val = -1.0f;

  bool kick_initiated = false;
  float last_kick_val = -1.0f;

  uint32_t last_print_tick = 0;
  static const uint32_t VOLTAGE_PRINT_INTERVAL_MS = 250;

  uint32_t last_print_tick = 0;
  static const uint32_t VOLTAGE_PRINT_INTERVAL_MS = 250;

  for (;;) {
    RobotCommandMsg cmd = robot.GetCommand();

    // --- Periodic SPI Voltage Read & UART Print ---
    uint32_t current_tick = GetCurrentTimeMs();
    if ((current_tick - last_print_tick) >= VOLTAGE_PRINT_INTERVAL_MS) {
      last_print_tick = current_tick;
      float voltage = robot.GetKickerVoltage();
      float temp = robot.GetKickerTemperature();
      UART_PRINTF(
          "[TaskManager::KickerTask]: Cap Voltage = %0.2f V | Temp = %0.2f "
          "C\r\n",
          voltage, temp);
    }

    // --- chargeVal handling ---
    if (cmd.chargeVal != last_charge_val) {
      last_charge_val = cmd.chargeVal;
    }

    static bool charge_refused = false;

    if (cmd.chargeVal == 1.0f && !charging_initiated && !charge_refused) {
      charging_initiated = robot.chargeKicker();
      if (!charging_initiated) {
        charge_refused = true;
      }
    } else if (cmd.chargeVal == 0.0f && charging_initiated) {
      robot.stopChargeKicker();
      charging_initiated = false;
      was_ready = false;
    } else if (cmd.chargeVal == 0.0f) {
      charge_refused = false;
    }

    if (robot.UpdateKickerChargeTimer()) {
      was_ready = false;
    }

    // --- kickVal handling (Mapped to Velocity) ---
    if (cmd.kickVal != last_kick_val) {
      last_kick_val = cmd.kickVal;
    }

    if (cmd.kickVal > 0.0f && !kick_initiated) {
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