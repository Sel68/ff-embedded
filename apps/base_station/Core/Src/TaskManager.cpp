#include "TaskManager.h"

TaskHandle_t TaskManager::comm_task_handle = nullptr;

TaskManager::TaskManager() {}

void TaskManager::CreateTasks() {
  CreateCommTask();
  // CreateRadioTask(); TODO: later
  // CreateOtherTask();
}

void TaskManager::CreateCommTask() {
  // NOTE: Task size is taken in words
  BaseType_t comm_task_status =
      xTaskCreate(CommTask, "CommTask", TaskSize::comm_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &comm_task_handle);
  if (comm_task_status != pdPASS) {
    // TODO: uart lib
    // UART_PRINT("[stm::TaskManager::CreateCommTask]: Failed to create udp task\r\n");
  }
}

void TaskManager::CreateRadioTask() {}

TaskManager::~TaskManager() { 
 TaskManager::comm_task_handle = nullptr; 
}