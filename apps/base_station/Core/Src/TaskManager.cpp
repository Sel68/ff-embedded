#include "TaskManager.h"

TaskHandle_t TaskManager::comm_task_handle = nullptr;
TaskHandle_t TaskManager::comm_interrupt_task_handle = nullptr;
TaskHandle_t TaskManager::uart_task_handle = nullptr;

TaskManager::TaskManager() {}

void TaskManager::CreateTasks() {
  CreateUartTask();
  CreateCommInterruptTask();
  CreateCommTask();
  // CreateRadioTask(); TODO: later
  // CreateOtherTask();
}

void TaskManager::CreateUartTask() {
  // NOTE: Task size is taken in words
  UART_TX_Init(&huart2);  // TODO: Might have to move
  BaseType_t uart_task_status =
      xTaskCreate(UART_TX_Task, "UartTXTask", TaskSize::uart_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 2, &uart_task_handle);
  if (uart_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateUartTask]: Failed to create uart task\r\n");
  }
}

void TaskManager::CreateCommTask() {
  // NOTE: Task size is taken in words
  BaseType_t comm_task_status =
      xTaskCreate(CommTask, "CommTask", TaskSize::comm_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &comm_task_handle);
  if (comm_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateCommTask]: Failed to create comm task\r\n");
  }
}

void TaskManager::CreateCommInterruptTask() {
  // NOTE: Task size is taken in words
  BaseType_t comm_interrupt_task_status = xTaskCreate(
      CommInterruptTask, "CommInterruptTask", TaskSize::comm_interrupt_task_size_bytes / 4, NULL,
      tskIDLE_PRIORITY + 4, &comm_interrupt_task_handle);
  if (comm_interrupt_task_status != pdPASS) {
    UART_PRINT(
        "[stm::TaskManager::CreateCommInterruptTask]: Failed to create comm interrupt task\r\n");
  }
}

TaskManager::~TaskManager() { 
 TaskManager::comm_task_handle = nullptr; 
}