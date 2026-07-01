#include "TaskManager.h"
#include "usart.h"
#include "UartDMA.h"

TaskHandle_t TaskManager::sensor_task_handle = nullptr;
TaskHandle_t TaskManager::position_task_handle = nullptr;
TaskHandle_t TaskManager::comm_task_handle = nullptr;
TaskHandle_t TaskManager::comm_interrupt_task_handle = nullptr;
TaskHandle_t TaskManager::uart_task_handle = nullptr;

TaskManager::TaskManager() {}

void TaskManager::CreateTasks() {
  // CreateSensorTask();
  // CreatePositionTask();
  CreateCommInterruptTask();
  CreateCommTask();
  // CreateRadioTask(); TODO: later
  // CreateOtherTask();
}

void TaskManager::CreateSensorTask() {
  // NOTE: Task size is taken in words
  BaseType_t status_task_status =
      xTaskCreate(SensorTask, "SensorTask", TaskSize::sensor_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &sensor_task_handle);
  if (status_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateSensorTask]: Failed to create sensor task\r\n");
  }
}

void TaskManager::CreatePositionTask() {
  // NOTE: Task size is taken in words
  BaseType_t position_task_status =
      xTaskCreate(PositionTask, "PositionTask", TaskSize::fusion_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &position_task_handle);
  if (position_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreatePositionTask]: Failed to create position task\r\n");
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

void TaskManager::CreateCommTask() {
  // NOTE: Task size is taken in words
  BaseType_t comm_task_status =
      xTaskCreate(CommTask, "CommTask", TaskSize::comm_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &comm_task_handle);
  if (comm_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateCommTask]: Failed to create comm task\r\n");
  }
}

void TaskManager::CreateUartTask() {
  // NOTE: Task size is taken in words
  UART_TX_Init(&huart6);
  BaseType_t comm_task_status =
      xTaskCreate(UART_TX_Task, "UartTXTask", TaskSize::uart_task_bytes, NULL,
                  tskIDLE_PRIORITY + 3, &uart_task_handle);
  if (comm_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateUartTask]: Failed to create uart task\r\n");
  }
}

TaskManager::~TaskManager() {
  TaskManager::sensor_task_handle = nullptr;
  TaskManager::position_task_handle = nullptr;
  TaskManager::comm_task_handle = nullptr;
  TaskManager::uart_task_handle= nullptr;
}