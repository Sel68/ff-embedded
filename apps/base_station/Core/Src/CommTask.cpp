#include <string>

#include "BaseStationComm.h"
#include "FreeRTOS.h"
#include "NetworkConfig.h"
#include "RobotComm.h"
#include "Sx1280.h"
#include "SystemConstants.h"
#include "TaskManager.h"

// TODO: Remove when robot code is moved to main board
uint8_t device_id = DEVICE_ID;
// uint8_t device_id = 0;
extern SemaphoreHandle_t sx1280_rx_sem;
extern SemaphoreHandle_t sx1280_tx_sem;  // ,

void UDPInit() { socket(0, Sn_MR_UDP, NetworkConfig::base_station_port, 0); }

void TaskManager::CommTask(void* argument) {
  if (device_id == 0) {
    UDPInit();
  }

  sx1280_rx_sem = xSemaphoreCreateBinary();
  sx1280_tx_sem = xSemaphoreCreateBinary();

  sx1280_first_contact();
  if (sx1280_config_gfsk() != 0) {
    UART_PRINTF(COLOR_RED "[TaskManager::CommTask]: Failed GFSK config");
  }

  while (1) {
    if (device_id == 0) {
      /******************** BASE STATION COMMS *************/
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);

      RunBaseStationScheduler();
    }

    if (device_id != 0) {
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
      /******************* ROBOT COMMS *********************/

      RunRobotScheduler();
    }
  }
}
