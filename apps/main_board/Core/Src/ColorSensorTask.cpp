#include "ColorSensor.h"
#include "TaskManager.h"

/*
  TODO: Cleanup
*/

void TaskManager::ColorSensorTask(void* argument) {
  robot.color_sensor.Init();

  RobotIdResult result_id = {false, false, 0};
  for (uint8_t attempt = 0; attempt < 8; attempt++) {
    robot.color_sensor.ReadAll();
    robot.color_sensor.DetermineRobotId(result_id);
    if (result_id.valid) break;
    osDelay(pdMS_TO_TICKS(100));
  }

  UART_PRINTF(COLOR_GREEN "[TaskManager::ColorSensorTask]: Finished. Robot ID %d" COLOR_RESET
                          "\r\n",
              result_id.pattern_id);

  // Allow MotorSendTask to continue.
  if (motor_send_task_handle) xTaskNotifyGive(motor_send_task_handle);

  vTaskDelete(NULL);
}