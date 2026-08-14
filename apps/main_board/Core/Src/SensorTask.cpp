#include "ColorSensor.h"
#include "TaskManager.h"

ColorSensor color_sensor;

void TaskManager::SensorTask(void *argument)
{
  color_sensor.Init();

  // A single ReadAll() right after Init() doesn't give the sensors enough
  // time to settle (integration time is longer than the per-channel switch
  // delay), so the first read or two can be stale. Retry a few times,
  // keeping the last result, until we get a valid ID or run out of tries.
  RobotIdResult id = {false, false, 0};
  for (uint8_t attempt = 0; attempt < 8; attempt++)
  {
    color_sensor.ReadAll();
    id = color_sensor.DetermineRobotId();
    if (id.valid)
      break;
    osDelay(pdMS_TO_TICKS(100));
  }

  vTaskDelete(NULL);
}