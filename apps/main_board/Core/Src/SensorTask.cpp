#include "ColorSensor.h"
#include "TaskManager.h"

ColorSensor color_sensor;

void TaskManager::SensorTask(void* argument) {
  color_sensor.TurnOnLEDs();
  color_sensor.Init();

  color_sensor.ReadAll();
  osDelay(pdMS_TO_TICKS(100));
  // vTaskDelete(NULL);
}