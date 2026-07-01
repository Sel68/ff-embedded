#include "TaskManager.h"

void TaskManager::DefaultTask(void* argument) {
  for (;;) {
    osDelay(pdMS_TO_TICKS(1));
  }
}