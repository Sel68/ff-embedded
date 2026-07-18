#include "Timer.h"

#include "TaskManager.h"
#include "main.h"

extern volatile TaskHandle_t waiting_task;

void MicrosecondTimerInit(void) {
  __HAL_RCC_TIM5_CLK_ENABLE();
  TIM5->PSC = 83;  // 84 MHz / 84 = 1 MHz
  TIM5->ARR = 0xFFFFFFFF;
  TIM5->EGR = TIM_EGR_UG;
  TIM5->CNT = 0;
  TIM5->CR1 = TIM_CR1_CEN;
}

// Block the calling task for `us` microseconds (yields the CPU).
// Returns true if the timeout elapsed. For µs-scale precision.
bool WaitUs(uint32_t us) {
  if (us == 0) return true;
  waiting_task = xTaskGetCurrentTaskHandle();
  ulTaskNotifyValueClear(NULL, 0xFFFFFFFF);

  taskENTER_CRITICAL();
  uint32_t target = TIM2->CNT + us;
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, target);
  __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_CC1);
  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_CC1);  // ensure CC1 IRQ is on
  
  // If we were preempted and already missed the target, return immediately
  if ((int32_t)(TIM2->CNT - target) >= 0) {
    __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_CC1);
    taskEXIT_CRITICAL();
    return true;
  }
  taskEXIT_CRITICAL();
  
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  return true;
}

bool WaitUntilUs(uint32_t target_time_us) {
  uint32_t now = GetCurrentTimeUs();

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

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance == TIM2 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(waiting_task, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}