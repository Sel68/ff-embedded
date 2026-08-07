#include "TaskManager.h"

#include "SpiTask.h"
#include "UartDMA.h"
#include "usart.h"

TaskHandle_t TaskManager::sensor_task_handle = nullptr;
TaskHandle_t TaskManager::position_task_handle = nullptr;
TaskHandle_t TaskManager::comm_task_handle = nullptr;
TaskHandle_t TaskManager::comm_interrupt_task_handle = nullptr;
TaskHandle_t TaskManager::logging_task_handle = nullptr;
TaskHandle_t TaskManager::motor_task_handle = nullptr;
TaskHandle_t TaskManager::default_task_handle = nullptr;
TaskHandle_t TaskManager::robot_task_handle = nullptr;
TaskHandle_t TaskManager::imu_task_handle = nullptr;
TaskHandle_t TaskManager::spi_task_handle = nullptr;
TaskHandle_t TaskManager::motor_send_task_handle = nullptr;
TaskHandle_t TaskManager::kicker_task_handle = nullptr;
TaskHandle_t TaskManager::ir_task_handle = nullptr;
Robot robot;

TaskManager::TaskManager() {}

void TaskManager::CreateTasks() {
  CreateDefaultTask();
  CreateLoggingTask();
  // CreateUartTask();
  CreateLoggingTask();
  osDelay(100);

  // CreateSpiTask();
  // CreateSensorTask();
  // CreatePositionTask();
  CreateCommInterruptTask();
  CreateCommTask();
  // CreateRobotTask();
  CreateSpiTask();
  CreateImuTask();
  CreateMotorSendTask();
  CreateIrTask();
}

void TaskManager::CreateKickerTask() {
  UART_PRINTF("[TaskManager::CreateKickerTask]: Creating Kicker Task\r\n");
  BaseType_t status = xTaskCreate(KickerTask, "KickerTask", TaskSize::kicker_task_size_bytes / 4,
                                  NULL, tskIDLE_PRIORITY + 3, &kicker_task_handle);
  if (status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateKickerTask]: Failed to create kicker task\r\n");
  }
}

void TaskManager::CreateRobotTask() {
  // NOTE: Task size is taken in words
  BaseType_t robot_task_status =
      xTaskCreate(RobotTask, "RobotTask", TaskSize::robot_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &robot_task_handle);
  if (robot_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateRobotTask]: Failed to create robot task\r\n");
  }
}

void TaskManager::CreateImuTask() {
  BaseType_t imu_task_status = xTaskCreate(ImuTask, "ImuTask", TaskSize::imu_task_size_bytes / 4,
                                           NULL, tskIDLE_PRIORITY + 3, &imu_task_handle);
  if (imu_task_status != pdPASS) {
    UART_PRINTF("[TaskManager::CreateImuTask]: Failed to create imu task\r\n");
  }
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

void TaskManager::CreateLoggingTask() {
  // NOTE: Task size is taken in words
  UART_TX_Init(&huart6);  // TODO: Might have to move
  BaseType_t logging_task_status =
      xTaskCreate(LoggingTask, "LoggingTask", TaskSize::uart_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 2, &logging_task_handle);
  if (logging_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateLoggingTask]: Failed to create logging task\r\n");
  }
}

void TaskManager::CreateSpiTask() {
  SpiInit(&hspi4);

  // NOTE: Task size is taken in words
  BaseType_t spi_task_status = xTaskCreate(SpiTask, "SpiTask", TaskSize::spi_task_size_bytes / 4,
                                           NULL, tskIDLE_PRIORITY + 3, &spi_task_handle);
  if (spi_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateSpiTask]: Failed to create spi task\r\n");
  }
}

void TaskManager::CreateDefaultTask() {
  // NOTE: Task size is taken in words
  BaseType_t default_task_status =
      xTaskCreate(DefaultTask, "DefaultTask", TaskSize::default_task_bytes / 4, NULL,
                  tskIDLE_PRIORITY, &default_task_handle);
  if (default_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateDefaultTask]: Failed to create default task\r\n");
  }
}

void TaskManager::CreateMotorTask() {
  // NOTE: Task size is taken in words
  BaseType_t motor_task_status =
      xTaskCreate(MotorTask, "MotorTask", TaskSize::motor_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &motor_task_handle);
  if (motor_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateMotorTask]: Failed to create motor task\r\n");
  }
}

void TaskManager::CreateMotorSendTask() {
  // NOTE: Task size is taken in words
  BaseType_t motor_send_task_status =
      xTaskCreate(MotorSendTask, "MotorSendTask", TaskSize::motor_send_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &motor_send_task_handle);
  if (motor_send_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateSendMotorTask]: Failed to create motor send task\r\n");
  }
}
void TaskManager::CreateIrTask() {
  // NOTE: Task size is taken in words
  BaseType_t ir_task_status = xTaskCreate(IrTask, "IrTask", TaskSize::ir_task_size_bytes / 4, NULL,
                                          tskIDLE_PRIORITY + 3, &ir_task_handle);
  if (ir_task_status != pdPASS) {
    UART_PRINT("[stm::TaskManager::CreateIrTask]: Failed to create ir task\r\n");
  }
}
TaskManager::~TaskManager() {
  TaskManager::sensor_task_handle = nullptr;
  TaskManager::position_task_handle = nullptr;
  TaskManager::comm_task_handle = nullptr;
  // TaskManager::uart_task_handle = nullptr;
  TaskManager::kicker_task_handle = nullptr;
}

void TaskManager::DefaultTask(void* argument) {
  for (;;) {
    osDelay(pdMS_TO_TICKS(1));
  }
}
