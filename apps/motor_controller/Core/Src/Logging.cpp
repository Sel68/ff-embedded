#include "Motor.h"
#include "Uart.h"
#include "MotorFaults.h"

// 
void Motor::LoggingStep() {
  if (motor_state == MotorState::FAULT) {
    static int c = 0;
    c++;
    if (c <= 5) {
      UART_PRINTF("Motor fault. Reason %d. Hall %d. Inv %d\r\n", (uint32_t)fault_type, hall_state,
                  current_invalid);
      // c = 0;
    }
  }

  if (motor.update_commutation) {
    motor.update_commutation = false;
    // TODO: 48 ??? or 1
    // float denominator = 1.0f * hall_states_per_electrical_revolution * pole_pairs * motor.hall_dt_us;
    // float rpm = 0;
    // if (denominator == 0)
      // rpm = 1000000;
    // else
      // rpm = 60.0f * 1e6f / denominator;
    // int rpm_int = (int)rpm;
    // int rpm_frac = (int)((rpm - rpm_int) * 1000.0f);

    // UART_PRINTF("RPM %d.%03d, Hall %d. dt %lu us\r\n", rpm_int, rpm_frac, hall_state, motor.hall_dt_us);
    // UART_PRINTF("dt %d\r\n", motor.hall_dt_us);
  }
}