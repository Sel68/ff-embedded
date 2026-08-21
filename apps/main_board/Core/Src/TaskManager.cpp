#include "TaskManager.h"

#include "SpiTask.h"
#include "UartDMA.h"
#include "stream_buffer.h"
#include "usart.h"

TaskHandle_t TaskManager::color_sensor_task_handle = nullptr;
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

#define STREAM_BUF_SIZE 512  // total byte capacity of stream buffer

SemaphoreHandle_t spi1_tx_done_sem;
SemaphoreHandle_t spi4_tx_done_sem;
SemaphoreHandle_t log_tx_done_sem;
StreamBufferHandle_t log_tx_stream = nullptr;

void TaskManager::CreateDatastructures() {
  spi1_tx_done_sem = xSemaphoreCreateBinary();
  spi4_tx_done_sem = xSemaphoreCreateBinary();
  log_tx_done_sem = xSemaphoreCreateBinary();
  log_tx_stream = xStreamBufferCreate(STREAM_BUF_SIZE, 1);
}

/*
  => I2C ColorSensorTask => MotorSend (I2C Flash Motors) => MotorReceive
                                                         => Radio (Robot ID)
  => IMU
  => Kicker
  => Ir
  => Robot
*/

void TaskManager::CreateTasks() {
  VerifyRAMUsage();
  CreateDefaultTask();
  CreateLoggingTask();
  // CreateColorSensorTask();
  CreateCommInterruptTask();
  CreateCommTask();
  // CreateKickerTask();
  // CreateImuTask();
  // CreateMotorTask();
  // CreateMotorSendTask();
  // CreateIrTask();
  // CreateRobotTask();

  /*
    ColorSensor -> MotorSend -> MotorRecv

  */
}

void TaskManager::VerifyRAMUsage() {
  while (TaskSize::total_bytes >= configTOTAL_HEAP_SIZE) {
    UART_PRINTF(COLOR_RED
                "[TaskManager::VerifyRAMUsage]: ERROR! Tasks size %d, FreeRTOS Heap %d" COLOR_RESET
                "\r\n",
                TaskSize::total_bytes, configTOTAL_HEAP_SIZE);
    osDelay(1000);
  }
  UART_PRINTF(COLOR_GREEN
              "[TaskManager::VerifyRAMUsage]: Tasks size %d, FreeRTOS Heap %d" COLOR_RESET "\r\n",
              TaskSize::total_bytes, configTOTAL_HEAP_SIZE);
}

void TaskManager::CreateKickerTask() {
  UART_PRINTF("[TaskManager::CreateKickerTask]: Creating Kicker Task\r\n");
  BaseType_t status = xTaskCreate(KickerTask, "KickerTask", TaskSize::kicker_task_size_bytes / 4,
                                  NULL, tskIDLE_PRIORITY + 3, &kicker_task_handle);
  if (status != pdPASS) {
    UART_PRINT("[TaskManager::CreateKickerTask]: Failed to create kicker task\r\n");
  }
}

void TaskManager::CreateRobotTask() {
  // NOTE: Task size is taken in words
  BaseType_t robot_task_status =
      xTaskCreate(RobotTask, "RobotTask", TaskSize::robot_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &robot_task_handle);
  if (robot_task_status != pdPASS) {
    UART_PRINT("[TaskManager::CreateRobotTask]: Failed to create robot task\r\n");
  }
}

void TaskManager::CreateImuTask() {
  BaseType_t imu_task_status = xTaskCreate(ImuTask, "ImuTask", TaskSize::imu_task_size_bytes / 4,
                                           NULL, tskIDLE_PRIORITY + 2, &imu_task_handle);
  if (imu_task_status != pdPASS) {
    UART_PRINTF("[TaskManager::CreateImuTask]: Failed to create imu task\r\n");
  }
}

void TaskManager::CreateColorSensorTask() {
  // NOTE: Task size is taken in words
  BaseType_t color_sensor_task_status =
      xTaskCreate(ColorSensorTask, "ColorSensorTask", TaskSize::sensor_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &color_sensor_task_handle);
  if (color_sensor_task_status != pdPASS) {
    UART_PRINT("[TaskManager::CreateColorSensorTask]: Failed to create color sensor task\r\n");
  }
}

void TaskManager::CreateCommInterruptTask() {
  // NOTE: Task size is taken in words
  BaseType_t comm_interrupt_task_status = xTaskCreate(
      CommInterruptTask, "CommInterruptTask", TaskSize::comm_interrupt_task_size_bytes / 4, NULL,
      tskIDLE_PRIORITY + 5, &comm_interrupt_task_handle);
  if (comm_interrupt_task_status != pdPASS) {
    UART_PRINT("[TaskManager::CreateCommInterruptTask]: Failed to create comm interrupt task\r\n");
  }
}

void TaskManager::CreateCommTask() {
  // NOTE: Task size is taken in words
  BaseType_t comm_task_status =
      xTaskCreate(CommTask, "CommTask", TaskSize::comm_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 4, &comm_task_handle);
  if (comm_task_status != pdPASS) {
    UART_PRINT("[TaskManager::CreateCommTask]: Failed to create comm task\r\n");
  }
}

void TaskManager::CreateLoggingTask() {
  // NOTE: Task size is taken in words
  BaseType_t logging_task_status =
      xTaskCreate(LoggingTask, "LoggingTask", TaskSize::uart_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &logging_task_handle);
  if (logging_task_status != pdPASS) {
    UART_PRINT("[TaskManager::CreateLoggingTask]: Failed to create logging task\r\n");
  }
}

void TaskManager::CreateSpiTask() {
  // NOTE: Task size is taken in words
  BaseType_t spi_task_status = xTaskCreate(SpiTask, "SpiTask", TaskSize::spi_task_size_bytes / 4,
                                           NULL, tskIDLE_PRIORITY + 3, &spi_task_handle);
  if (spi_task_status != pdPASS) {
    UART_PRINT("[TaskManager::CreateSpiTask]: Failed to create spi task\r\n");
  }
}

void TaskManager::CreateDefaultTask() {
  // NOTE: Task size is taken in words
  BaseType_t default_task_status =
      xTaskCreate(DefaultTask, "DefaultTask", TaskSize::default_task_bytes / 4, NULL,
                  tskIDLE_PRIORITY, &default_task_handle);
  if (default_task_status != pdPASS) {
    UART_PRINT("[TaskManager::CreateDefaultTask]: Failed to create default task\r\n");
  }
}

void TaskManager::CreateMotorTask() {
  // NOTE: Task size is taken in words
  BaseType_t motor_task_status =
      xTaskCreate(MotorTask, "MotorTask", TaskSize::motor_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &motor_task_handle);
  if (motor_task_status != pdPASS) {
    UART_PRINT("[TaskManager::CreateMotorTask]: Failed to create motor task\r\n");
  }
}

void TaskManager::CreateMotorSendTask() {
  // NOTE: Task size is taken in words
  BaseType_t motor_send_task_status =
      xTaskCreate(MotorSendTask, "MotorSendTask", TaskSize::motor_send_task_size_bytes / 4, NULL,
                  tskIDLE_PRIORITY + 3, &motor_send_task_handle);
  if (motor_send_task_status != pdPASS) {
    UART_PRINT("[TaskManager::CreateSendMotorTask]: Failed to create motor send task\r\n");
  }
}
void TaskManager::CreateIrTask() {
  // NOTE: Task size is taken in words
  BaseType_t ir_task_status = xTaskCreate(IrTask, "IrTask", TaskSize::ir_task_size_bytes / 4, NULL,
                                          tskIDLE_PRIORITY + 3, &ir_task_handle);
  if (ir_task_status != pdPASS) {
    UART_PRINT("[TaskManager::CreateIrTask]: Failed to create ir task\r\n");
  }
}

void TaskManager::DefaultTask(void* argument) {
  for (;;) {
    osDelay(pdMS_TO_TICKS(1));
  }
}
