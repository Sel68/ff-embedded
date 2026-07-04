#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H

#include <cstring>
#include <string>

#include "FreeRTOS.h"
#include "FreeRTOSConfig.h"
#include "NetworkConfig.h"
#include "RadioMsg.h"
#include "Sx1280.h"
#include "Sx1280Port.h"
#include "Timer.h"
#include "Timing.h"
#include "Uart.h"
#include "UartDMA.h"
#include "W5500_conf.h"
#include "cmsis_os.h"
#include "gpio.h"
#include "main.h"
#include "semphr.h"
#include "task.h"

struct TaskSize {
  static constexpr int uart_task_size_bytes = 1024;
  static constexpr int comm_task_size_bytes = 3072;
  static constexpr int comm_interrupt_task_size_bytes = 3072;
};

class TaskManager {
 public:
  TaskManager();
  ~TaskManager();

  void CreateTasks();

  // Task handles
  static TaskHandle_t uart_task_handle;
  static TaskHandle_t comm_task_handle;
  static TaskHandle_t comm_interrupt_task_handle;

 private:
  static void CreateUartTask();
  static void CreateCommTask();
  static void CreateCommInterruptTask();

  static void UART_TX_Task(void* argument);
  static void CommTask(void* argument);
  static void CommInterruptTask(void* argument);
};

#endif  // TASK_MANAGER_H