#include "TaskManager.h"
#include "Uart.h"
#include "usart.h"

void TaskManager::IrTask(void* argument) {
  UART_PRINTF("[TaskManager::IrTask]: START\r\n");

  robot.sensors.ir_sensor.Init();
  for (;;) {
    uint32_t rx_size = 0;
    if (xTaskNotifyWait(0, 0xFFFFFFFF, &rx_size, portMAX_DELAY) != pdTRUE) continue;
    robot.sensors.ir_sensor.HandleRxEvent((uint16_t)rx_size);

    UART_PRINTF("IR: %d %d %d %d %d\r\n",
                robot.sensors.ir_sensor.GetReading(0),
                robot.sensors.ir_sensor.GetReading(1),
                robot.sensors.ir_sensor.GetReading(2),
                robot.sensors.ir_sensor.GetReading(3),
                robot.sensors.ir_sensor.GetReading(4));
  }
}