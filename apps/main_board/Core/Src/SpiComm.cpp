#include "TaskManager.h"
#include "spi.h"

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi) {
  BaseType_t hpw = pdFALSE;
  if (hspi == &hspi4) {
    vTaskNotifyGiveFromISR(TaskManager::imu_task_handle, &hpw);
  } else if (hspi == &hspi1) {
    vTaskNotifyGiveFromISR(TaskManager::comm_task_handle, &hpw);
  }
  portYIELD_FROM_ISR(hpw);
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi) {
  BaseType_t hpw = pdFALSE;
  if (hspi == &hspi4) {
    vTaskNotifyGiveFromISR(TaskManager::imu_task_handle, &hpw);
  } else if (hspi == &hspi1) {
    vTaskNotifyGiveFromISR(TaskManager::comm_task_handle, &hpw);
  }
  portYIELD_FROM_ISR(hpw);
}