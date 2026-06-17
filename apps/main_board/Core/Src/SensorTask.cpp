#include "ColorSensor.h"
#include "TaskManager.h"

ColorSensor color_sensor;

void TaskManager::SensorTask(void* argument) {
  color_sensor.TurnOnLEDs();
  color_sensor.Init();
  
  while (1) {
    color_sensor.ReadAll();
    osDelay(100);
  }
}