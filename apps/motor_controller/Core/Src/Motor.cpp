#include "Motor.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "DmaUart.h"
#include "PidController.h"
#include "Uart.h"
#include "adc.h"
#include "main.h"
#include "tim.h"
#include "usart.h"

#define PI 3.141592

Motor motor;

extern DMA_HandleTypeDef hdma_usart1_rx;

void Motor::ResetState() {
  // 0. Wait for 1 second
  for (int i = 0; i < 100; ++i) {
    SystemTime::DelayUs(20000);
  }
  // 1. Do some error recovery. Think how
  // 1. Clear the TIM1 Break Interrupt Flag (SR_BIF)
  __HAL_TIM_CLEAR_IT(&htim1, TIM_IT_BREAK);

  // 2. Re-enable the main output register (MOE)
  TIM1->BDTR |= TIM_BDTR_MOE;
  current_duty = 2.f;
  motor_state = MotorState::NORMAL;
  Init();
}

void Motor::ForceOutputsOff(void) {
  TIM1->CCER = 0;  // all six outputs disconnected
  TIM1->EGR = TIM_EGR_COMG;
}

void Motor::EnterFault(void) {
  // motor.speed_controller.out = 0.0f;
  // motor.speed_controller.integrator = 0.0f;

  /* Software-forced break: clear MOE immediately regardless of cause. */
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  ForceOutputsOff();
  motor_state = MotorState::FAULT;
}

uint8_t Motor::rx_dma_buffer[MotorComm::msg_size];

void Motor::Init(void) {
  fault_type = MotorFault::NONE;
  motor_state = MotorState::NORMAL;

  // Set the OC Threshold values by setting the value of STBY1 and STBY2. Threshod is 500mV now
  HAL_GPIO_WritePin(STBY_1_GPIO_Port, STBY_1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(STBY_2_GPIO_Port, STBY_2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(OC_SEL_GPIO_Port, OC_SEL_Pin, GPIO_PIN_RESET);  // TODO: SET WORKS

  // Receive from UART
  // Empty the uart fifo
  while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE)) {
    volatile uint32_t dummy = huart1.Instance->RDR;
    (void)dummy;
  }
  __HAL_UART_CLEAR_FLAG(&huart1,
                        UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
  __HAL_UART_SEND_REQ(&huart1, UART_RXDATA_FLUSH_REQUEST);

  HAL_NVIC_EnableIRQ(USART1_IRQn);

  HAL_StatusTypeDef status =
      HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_dma_buffer, MotorComm::msg_size);
  __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);

  // DIRECTLY GIVING IT HIGH DUTY CAUSES OVERCURRENT, RAISING THE INTERRUPT
  SetDutyPercent(current_duty); /* fixed open-loop test speed - adjust as needed */

  // start the encoder
  // HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIMEx_HallSensor_Start(&htim2);
  // motor.enc_last_cnt = __HAL_TIM_GET_COUNTER(&htim3);

  // PID speed control
  // // TODO: FIX THESE GAINS BY TESTING
  // float Kp = 0.2f;
  // float Ki = Kp / 10.0f;
  // float T = 0.001f;  // since our speed control loop is 1KHz
  // float limMin = 0.0f;
  // float limMax = 0.0f;  // start at 0 so ramp begins from 0 speed.
  // speed_controller.Init(Kp, Ki, T, limMin, limMax);

  // start the speed loop  --- 1KHz
  // HAL_TIM_Base_Start_IT(&htim14);

  // read the value of current and voltage
  // s_adc_seq_rank = 0;
  // HAL_ADC_Start_IT(&hadc);

  // Automatic output disabled we enable the timer output expicitly
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);

  // Enable Main Output (MOE) to let PWM drive the physical pins
  TIM1->BDTR |= TIM_BDTR_MOE;
  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);  // add this line

  uint8_t initial_hall = (uint8_t)(HallA_GPIO_Port->IDR & 0x07);

  UpdateCommutation(initial_hall);  // align outputs to current rotor position before spinning
  last_hall_state = initial_hall;

  t_start = TIM16->CNT;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size) {
  if (huart->Instance == USART1) {
    HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
    motor.current_size = Size;
    motor.received_command = true;
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
  if (huart->Instance == USART1) {
  }
}
