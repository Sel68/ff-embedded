#include "Timer.h"

#include "TaskManager.h"
#include "main.h"

volatile TaskHandle_t waiting_task = NULL;

bool WaitMs(uint32_t ms) { return WaitUs(ms * 1000); }

// Block the calling task for `us` microseconds (yields the CPU).
// Returns true if the timeout elapsed. For µs-scale precision.
bool WaitUs(uint32_t us) {
  // UART_PRINTF("wait us remain: %d\r\n", us);
  if (us == 0) return true;
  waiting_task = xTaskGetCurrentTaskHandle();
  ulTaskNotifyValueClear(NULL, 0xFFFFFFFF);

  uint32_t target = TIM2->CNT + us;
  // UART_PRINTF("target: %d\r\n", target);
  // __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, target);
  // __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_CC1);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, target);
  __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_CC1);
  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_CC1);  // ensure CC1 IRQ is on
  // UART_PRINTF("target2: %d\r\n", target);
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  // UART_PRINTF("leaving...: %d\r\n", target);
  return true;
}

bool WaitUntilUs(uint32_t target_time_us) {
  uint32_t now = GetCurrentTimeUs();
  // UART_PRINTF("now: %d\r\n", now);

  // Already at or past the target.
  if (now >= target_time_us) {
    return true;
  }

  uint32_t remaining = target_time_us - now;

  // WaitUs() only accepts uint32_t.
  if (remaining > UINT32_MAX) {
    remaining = UINT32_MAX;
  }

  return WaitUs((uint32_t)remaining);
}

extern "C" void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance == TIM2 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(waiting_task, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}