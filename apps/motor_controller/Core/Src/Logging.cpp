#include "Motor.h"
#include "MotorConfig.h"
#include "Uart.h"

void Motor::LoggingStep() {
  if (motor_state == MotorState::FAULT) {
    static int c = 0;
    c++;
    if (c <= 100) UART_PRINTF("Fault type %d\r\n", (uint32_t)fault_type);
  }
}