#include "IMU.h"
#include "TaskManager.h"
#include "Timer.h"
#include "Timing.h"

int diff[200];
int i = 0;

void TaskManager::ImuTask(void* argument) {
  UART_PRINTF(COLOR_GREEN "[TaskManager::ImuTask]: Start" COLOR_RESET "\r\n");
  robot.sensors.imu.Init();

  // TODO: Store and get from flash memory later on
  robot.sensors.imu.Calibrate_Gyro();

  int t_last = GetCurrentTimeUs();

  for (;;) {
    if (robot.sensors.imu.IsNewDataAvailable()) {
      robot.sensors.imu.ReadAll();
    }

    // 1 KHz. Tigers do 2 KHz to decrease latency. Internal gyro timing is 1 KHz
    // osDelay(pdMS_TO_TICKS(1000));
    int t_cur = GetCurrentTimeUs();
    diff[i++] = t_cur - t_last;
    t_last = t_cur;
    if (i == 100) {
      i = 0;
      int total = 0;
      for (int j = 0; j < 90; ++j) {
        total += diff[j];
      }
      UART_PRINTF("gap: %d\r\n", total / 90);
    }
    WaitUs(1000);
  }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi) {
  if (hspi == &hspi4) {
    BaseType_t hpw = pdFALSE;
    // xSemaphoreGiveFromISR(txDoneSem, &hpw);
    vTaskNotifyGiveFromISR(TaskManager::imu_task_handle, &hpw);
    portYIELD_FROM_ISR(hpw);
  }
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi) {
  if (hspi == &hspi4) {
    BaseType_t hpw = pdFALSE;
    // xSemaphoreGiveFromISR(txDoneSem, &hpw);
    vTaskNotifyGiveFromISR(TaskManager::imu_task_handle, &hpw);
    portYIELD_FROM_ISR(hpw);
  }
}