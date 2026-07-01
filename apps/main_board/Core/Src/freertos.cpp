#include "FreeRTOS.h"

#include "TaskManager.h"
#include "cmsis_os2.h"
#include "main.h"
#include "task.h"

osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
    .name = "defaultTask",
    .stack_size = 128 * 4,
    .priority = (osPriority_t)osPriorityNormal,
};


void StartDefaultTask(void* argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
 * @brief  FreeRTOS initialization
 * @param  None
 * @retval None
 */
void MX_FREERTOS_Init(void) {
  static TaskManager task_manager;
  task_manager.CreateTasks();

  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);
}

/*
Function implementing the defaultTask thread.
*/ 
void StartDefaultTask(void* argument) {
  for (;;) {
    osDelay(1);
  }
}
