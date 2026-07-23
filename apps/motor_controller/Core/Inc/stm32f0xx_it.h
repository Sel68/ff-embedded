#ifndef __STM32F0xx_IT_H
#define __STM32F0xx_IT_H

#ifndef __cplusplus
extern "C" {
#endif

void NMI_Handler(void);
void HardFault_Handler(void);
void SVC_Handler(void);
void PendSV_Handler(void);
void SysTick_Handler(void);
void WWDG_IRQHandler(void);
void DMA1_Channel2_3_IRQHandler(void);
void DMA1_Channel1_IRQHandler(void);
void ADC1_IRQHandler(void);
void TIM1_BRK_UP_TRG_COM_IRQHandler(void);
void TIM1_CC_IRQHandler(void);
void TIM3_IRQHandler(void);
void TIM14_IRQHandler(void);
void USART1_IRQHandler(void);

#ifndef __cplusplus
}
#endif

#endif