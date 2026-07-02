#include "FreeRTOS.h"

#include "TaskManager.h"
#include "cmsis_os2.h"
#include "main.h"
#include "task.h"


void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
 * @brief  FreeRTOS initialization
 * @param  None
 * @retval None
 */
void MX_FREERTOS_Init(void) {
  static TaskManager task_manager;
  task_manager.CreateTasks();

}
