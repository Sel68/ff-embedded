#include "Interrupts.h"

#include "TaskManager.h"

BaseType_t higher_priority_task_worken = pdFALSE;

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  if (GPIO_Pin == RADIO_IRQ_Pin) {  // TX, RX, TIMEOUT
    vTaskNotifyGiveFromISR(TaskManager::comm_interrupt_task_handle, &higher_priority_task_worken);
  } else if (GPIO_Pin == RADIO_BUSY_Pin) {  // BUSY
    if (robot.radio.chip_busy_sem)
      xSemaphoreGiveFromISR(robot.radio.chip_busy_sem, &higher_priority_task_worken);
  } else {
    UART_PRINTF(COLOR_RED "[TaskManager::CommInterruptTask]: UNKNOWN INTERRUPT" COLOR_RESET
                          "\r\n");
  }

  portYIELD_FROM_ISR(higher_priority_task_worken);
}