#include <string>

#include "BaseStationComm.h"
#include "FreeRTOS.h"
#include "NetworkConfig.h"
#include "RobotComm.h"
#include "Sx1280.h"
#include "SystemConstants.h"
#include "TaskManager.h"

// TODO: Remove when robot code is moved to main board
uint8_t device_id = 1;

void TaskManager::CommTask(void* argument) {
  // InitSx1280();
  // InitW5500();

  sx1280_first_contact();
  if (sx1280_config_gfsk() != 0) {
    UART_PRINTF(COLOR_RED "[TaskManager::CommTask]: Failed GFSK config");
  }

  while (1) {
    UART_PRINT("fdsfdsf\r\n");
    if (device_id == 0) {
      UART_PRINT("fdsfdsf\r\n");
      /******************** BASE STATION COMMS *************/
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);

      RunBaseStationScheduler();
    }

    if (device_id != 0) {
      UART_PRINTF("rob\r\n");
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
      /******************* ROBOT COMMS *********************/

      RunRobotScheduler();
    }
  }
}
