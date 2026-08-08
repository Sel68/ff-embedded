#include "Motor.h"

#include <cmath>
#include <cstring>

#include "OmniKinematics.h"
#include "SystemConstants.h"
#include "TaskManager.h"
#include "Uart.h"
#include "UartDMA.h"
#include "usart.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Static members must carry the section attribute
__attribute__((section(".motor_dma"), aligned(32))) uint8_t
    Motor::rx_dma_buffer[SystemConstants::num_motors][MotorComm::msg_size];

__attribute__((section(".motor_dma"), aligned(32))) uint8_t
    Motor::tx_dma_buffer[SystemConstants::num_motors][MotorComm::msg_size];

void Motor::Init() {
  // initialization logic for the motor
}

void Motor::SetBodyVelocity(float vx, float vy, float w) {
  ChassisVelocity target = {vx, vy, w};

  // X-Drive omni configuration for WSAD mapping
  static std::array<WheelConfig, SystemConstants::num_drive_motors + 1> wheel_configs = {
      {{0.2, 7.0 * M_PI / 4.0, 5.0 * M_PI / 4.0, 0.05},  // Motor 1
       {0.2, 5.0 * M_PI / 4.0, 3.0 * M_PI / 4.0, 0.05},  // Motor 2
       {0.2, 3.0 * M_PI / 4.0, M_PI / 4.0, 0.05},        // Motor 3
       {0.2, M_PI / 4.0, 7.0 * M_PI / 4.0, 0.05},
       {0.2, M_PI / 4.0, 7.0 * M_PI / 4.0, 0.05}}};  // Motor 4

  static OmniKinematics kin(wheel_configs, 100.0);

  std::array<double, SystemConstants::num_drive_motors + 1> wheel_vels =
      kin.ChassisToWheels(target);

  // send wheel speedss
  for (int i = 0; i < SystemConstants::num_drive_motors + 1; ++i) {
    SendWheelSpeed(i, wheel_vels[i]);
    UART_PRINTF("whleel %d speed %0.2f\r\n", i, wheel_vels[i]);
  }
}

void Motor::GetEncoderData(float* encoder_outputs) {
  // Read encoder data
}

void Motor::StopAll() {
  for (int i = 0; i < SystemConstants::num_drive_motors + 1; ++i) {
    SendWheelSpeed(i + 1, 0.0f);
  }
}

void Motor::SendWheelSpeed(int wheel_id, float speed) {
  // hardware logic
  current_speed[wheel_id] = speed;
}

void ParseMotorResponse(const uint8_t* buffer) {
  uint8_t motor_id = buffer[0];
  uint16_t dt = (uint16_t)buffer[1] | ((uint16_t)buffer[2] << 8);
  uint8_t state = buffer[3];
  uint8_t fault = buffer[4];
  UART_PRINTF(COLOR_GREEN "[MotorTask]: id=%d, dt=%d, state=%d, fault=%d" COLOR_RESET "\r\n",
              motor_id, dt, state, fault);
}

// void Motor::ReceiveMotorResponse(uint8_t motor_id) {
//   uint8_t i = idx[motor_id];
//   uint8_t rx_tail = rxTail[motor_id];
//   UART_HandleTypeDef* uart = wheel_to_uart[motor_id];
//   uint8_t ctr = __HAL_DMA_GET_COUNTER(uart->hdmarx);
//   uint16_t head = MotorComm::msg_size - ctr;
//   UART_PRINTF("head %d, ctr %d, rx_tail %d, i %d\r\n", head, ctr, rx_tail, i);
//   while (rx_tail != head) {
//     uint8_t c = rx_dma_buffer[motor_id][rx_tail];
//     UART_PRINTF("c %d\r\n", c);
//     rx_tail = (rx_tail + 1u) & MotorComm::msg_mask;
//     if (c == 0xff) {
//       ParseMotorResponse(rx_buffer[motor_id]);
//       i = 0;
//     } else if (c != 0xfe && i < MotorComm::temp_buffer_size - 1u) {
//       rx_buffer[motor_id][i] = c;
//       ++i;
//     }
//   }
//   rxTail[motor_id] = rx_tail;
//   idx[motor_id] = i;
// }

void Motor::RegisterMotor(uint8_t motor_id) {
  UART_PRINTF("Registered %d. %s\r\n", motor_id, rx_buffer);
}

void Motor::ReceiveMotorResponse(uint8_t motor_id) {
  uint8_t i = idx[motor_id];
  uint8_t rx_tail = rxTail[motor_id];
  UART_HandleTypeDef* uart = wheel_to_uart[motor_id];
  uint8_t ctr = __HAL_DMA_GET_COUNTER(uart->hdmarx);
  uint16_t head = MotorComm::msg_size - ctr;
  while (rx_tail != head) {
    char c = (char)rx_dma_buffer[motor_id][rx_tail];
    rx_tail = (rx_tail + 1u) & MotorComm::msg_mask;
    if (c == '\n') {
      rx_buffer[motor_id][i] = '\0';
      if (!registered_motor[motor_id]) {
        RegisterMotor(motor_id);
        registered_motor[motor_id] = true;
        return;
      }
      UART_PRINTF(COLOR_GREEN "[MotorTask]: %d, %d, %d, %s" COLOR_RESET "\r\n", motor_id, head,
                  rx_tail, rx_buffer[motor_id]);
      SanityCheck();
      i = 0;
    } else if (c != '\r' && i < MotorComm::temp_buffer_size - 1u) {
      rx_buffer[motor_id][i] = c;
      ++i;
    }
  }
  rxTail[motor_id] = rx_tail;
  idx[motor_id] = i;
}

void Motor::SanityCheck() {
  // parse trailing integer from "I am motor N"
  uint32_t count;
  if (sscanf((char*)MotorComm::temp_receive_buffer, "I am motor %lu", &count) == 1) {
    if (!haveLast) {
      haveLast = true;  // first message: just seed, no check
    } else {
      int32_t delta = (int32_t)(count - lastCount);
      if (delta == 1) {
        // perfect, in sequence
      } else if (delta > 1) {
        uint32_t missed = delta - 1;
        missedTotal += missed;
        UART_PRINTF("[Motor] MISSED %lu (jumped %lu -> %lu), total missed %lu\r\n", missed,
                    lastCount, count, missedTotal);
      } else {
        // delta <= 0: duplicate or reset/rollback
        UART_PRINTF(COLOR_RED "[Motor] OUT-OF-ORDER: %lu after %lu" COLOR_RESET "\r\n", count,
                    lastCount);
      }
    }
    lastCount = count;
  }
}

uint8_t Motor::UartToWheel(UART_HandleTypeDef* huart) {
  if (huart == &huart5) return 0;  // Dribbler
  if (huart == &huart1) return 1;
  if (huart == &huart7) return 2;
  if (huart == &huart4) return 3;
  if (huart == &huart3) return 4;
  return 5;
}