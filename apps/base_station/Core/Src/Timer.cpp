#include "Timer.h"

#include "TaskManager.h"
#include "main.h"
#include "tim.h"

extern volatile TaskHandle_t waiting_task;

void MicrosecondTimerInit(void) {
  __HAL_RCC_TIM5_CLK_ENABLE();
  TIM5->PSC = 83;  // 84 MHz / 84 = 1 MHz
  TIM5->ARR = 0xFFFFFFFF;
  TIM5->EGR = TIM_EGR_UG;
  TIM5->CNT = 0;
  TIM5->CR1 = TIM_CR1_CEN;
}

uint32_t GetUs(void) { return TIM5->CNT; }

// Block the calling task for `us` microseconds (yields the CPU).
// Returns true if the timeout elapsed. For µs-scale precision.
bool WaitUs(uint32_t us) {
  if (us == 0) return true;
  waiting_task = xTaskGetCurrentTaskHandle();
  ulTaskNotifyValueClear(NULL, 0xFFFFFFFF);

  __HAL_TIM_SET_AUTORELOAD(&htim2, us);
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  HAL_TIM_Base_Start_IT(&htim2);  // OPM makes it one-shot; HAL enables UIE + clears flags

  // UART_PRINTF("he1y\r\n");
  uint32_t n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  // UART_PRINTF("hey\r\n");
  if (n == 0) {
    HAL_TIM_Base_Stop_IT(&htim2);
    waiting_task = NULL;
    return false;
  }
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