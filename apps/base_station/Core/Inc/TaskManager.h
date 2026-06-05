#ifndef TASK_MANAGER_H

#include "FreeRTOS.h"
#include "FreeRTOSConfig.h"
#include "cmsis_os.h"
#include "task.h"
#include "Uart.h"
#include "EthernetInterface.h"
#include "Timing.h"

struct TaskSize {
  static constexpr int comm_task_size_bytes = 1024;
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

  // TODO: maybe static
  static void CommTask(void* argument);
  static void RadioTask();
};

#endif  // TASK_MANAGER_H