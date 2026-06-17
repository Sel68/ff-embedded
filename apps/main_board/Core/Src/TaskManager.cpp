#include "TaskManager.h"

TaskHandle_t TaskManager::sensor_task_handle = nullptr;
TaskHandle_t TaskManager::imu_task_handle = nullptr;
TaskHandle_t TaskManager::mag_task_handle = nullptr;
TaskHandle_t TaskManager::comm_task_handle = nullptr;

TaskManager::TaskManager() {}

void TaskManager::CreateTasks() {
  // CreateSensorTask();
  // CreateImuTask();
   CreateMagnetometerTask();
  // CreateCommTask();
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

void TaskManager::CreateImuTask() {
  // NOTE: Task size is taken in words
  BaseType_t imu_task_status =
      xTaskCreate(ImuTask, "ImuTask", TaskSize::imu_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &imu_task_handle);
  if (imu_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateImuTask]: Failed to create imu task\r\n");
  }
}

void TaskManager::CreateMagnetometerTask()
{
    // NOTE: Task size is taken in words
  BaseType_t mag_task_status =
      xTaskCreate(MagnetometerTask, "MagnetometerTask", TaskSize::mag_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &mag_task_handle);
  if (mag_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateMagnetometerTask]: Failed to create magnetometer task\r\n");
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

TaskManager::~TaskManager() { 
  TaskManager::sensor_task_handle = nullptr; 
  TaskManager::imu_task_handle = nullptr;
  TaskManager::mag_task_handle = nullptr;
  TaskManager::comm_task_handle = nullptr;
}