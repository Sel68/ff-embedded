#include "ColorSensor.h"
#include "TaskManager.h"

ColorSensor color_sensor;

void TaskManager::SensorTask(void* argument) {
  color_sensor.TurnOnLEDs();
  color_sensor.Init();
  UART_PRINT("[stm::TaskManager::SensorTask]: Reading color sensor data\r\n");
  while (1) {
    //UART_PRINT("[stm::TaskManager::SensorTask]: Reading color sensor data\r\n");
    color_sensor.ReadAll();

    osDelay(100);
  }
}