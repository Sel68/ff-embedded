#include "UartComm.h"

#include "TaskManager.h"
#include "usart.h"

extern SemaphoreHandle_t log_tx_done_sem;
extern SemaphoreHandle_t motor_tx_done_sem;

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  if (huart->Instance == USART1) {
    // circular DMA usually survives ORE; clear and notify the task to resync if needed
    __HAL_UART_CLEAR_FLAG(huart,
                          UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
    if (TaskManager::motor_task_handle)
      vTaskNotifyGiveFromISR(TaskManager::motor_task_handle, &xHigherPriorityTaskWoken);
  }
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size) {
  BaseType_t hpw = pdFALSE;

  if (huart->Instance == UART8) {
    // Pass the received byte count straight through as the notification
    // value - IrSensor::HandleRxEvent needs it to know where the line ends.
    if (TaskManager::ir_task_handle)
      xTaskNotifyFromISR(TaskManager::ir_task_handle, Size, eSetValueWithOverwrite, &hpw);
    portYIELD_FROM_ISR(hpw);
    return;
  }

  uint8_t motor_id = robot.motor.UartToWheel(huart);
  if (motor_id >= SystemConstants::num_motors) return;

  // Set bit w so multiple wheels firing before the task runs are all captured.
  if (TaskManager::motor_task_handle)
    xTaskNotifyFromISR(TaskManager::motor_task_handle, (1u << motor_id), eSetBits, &hpw);

  portYIELD_FROM_ISR(hpw);
}

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart) {
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  if (huart->Instance == USART1) {
    if (motor_tx_done_sem) xSemaphoreGiveFromISR(motor_tx_done_sem, &xHigherPriorityTaskWoken);
  } else if (huart->Instance == USART6) {
    if (log_tx_done_sem) xSemaphoreGiveFromISR(log_tx_done_sem, &xHigherPriorityTaskWoken);
  }
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}