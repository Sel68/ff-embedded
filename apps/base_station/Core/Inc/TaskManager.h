#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H

#include <cstring>
#include <string>

#include "FreeRTOS.h"
#include "FreeRTOSConfig.h"
#include "NetworkConfig.h"
#include "RadioMsg.h"
#include "Timing.h"
#include "Uart.h"
#include "semphr.h"
#include "W5500_conf.h"
#include "cmsis_os.h"
#include "gpio.h"
#include "main.h"
#include "Sx1280Port.h"
#include "Sx1280.h"
#include "task.h"

struct TaskSize {
  static constexpr int comm_task_size_bytes = 3072;
};

class TaskManager {
 public:
  TaskManager();
  ~TaskManager();

  void CreateTasks();

  // Task handles
  static TaskHandle_t comm_task_handle;

 private:
  static void CreateCommTask();
  static void CreateRadioTask();

  static void CommTask(void* argument);
  static void RadioTask();
};

#endif  // TASK_MANAGER_H