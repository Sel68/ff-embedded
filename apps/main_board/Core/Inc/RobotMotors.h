#ifndef ROBOT_MOTORS_H
#define ROBOT_MOTORS_H

#include <cstdint>

#include "MotorConfig.h"
#include "SystemConstants.h"
#include "usart.h"

class Motors {
 public:
  // Hw
  void ReceiveMotorResponse(uint8_t motor_id);
  void SendMotorCommand();
  uint8_t UartToWheel(UART_HandleTypeDef* huart);

  void Init();
  void SetBodyVelocity(float vx, float vy, float w);
  void GetEncoderData(float* encoder_outputs);
  void StopAll();  // failsafe

  // Receive buffers
  uint8_t rx_buffer[SystemConstants::num_motors][MotorComm::temp_buffer_size];
  uint16_t rxTail[SystemConstants::num_motors] = {0, 0, 0, 0, 0};
  uint8_t idx[SystemConstants::num_motors] = {0, 0, 0, 0, 0};

  // DMA buffers
  __attribute__((
      section(".motor_dma"),
      aligned(32))) static uint8_t rx_dma_buffer[SystemConstants::num_motors][MotorComm::msg_size];
  __attribute__((
      section(".motor_dma"),
      aligned(32))) static uint8_t tx_dma_buffer[SystemConstants::num_motors][MotorComm::msg_size];

  IRQn_Type wheel_uart_irq[SystemConstants::num_motors] = {UART5_IRQn, USART1_IRQn, UART7_IRQn,
                                                           UART4_IRQn, USART3_IRQn};

  // Lookup: UART <---> Wheel
  UART_HandleTypeDef* wheel_to_uart[SystemConstants::num_motors] = {&huart5, &husart1, &huart7,
                                                                    &huart4, &husart3};

  int32_t current_speed[SystemConstants::num_motors] = {0, 0, 0, 0, 0};

 private:
  void SendWheelSpeed(int wheel_id, float speed);
  void SanityCheck();
  void RegisterMotor(uint8_t motor_id);

  // Motors registration
  bool registered_motor[SystemConstants::num_motors] = {false};

  // Sanity Check
  uint32_t lastCount = 0;
  bool haveLast = false;
  uint32_t missedTotal = 0;
};

#endif  // ROBOT_MOTORS_H