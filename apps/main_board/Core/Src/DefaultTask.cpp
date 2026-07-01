#include "TaskManager.h"

void TaskManager::DefaultTask(void* argument) {
  for (;;) {
    osDelay(1);
  }
}