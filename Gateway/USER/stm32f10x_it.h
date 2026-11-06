#ifndef GATEWAY_INTERRUPTS_H
#define GATEWAY_INTERRUPTS_H
#include "gateway_config.h"
void SysTick_Handler(void);
void DMA1_Channel6_IRQHandler(void);
void DMA1_Channel7_IRQHandler(void);
void USART2_IRQHandler(void);
void DMA1_Channel4_IRQHandler(void);
void DMA1_Channel5_IRQHandler(void);
void SPI2_IRQHandler(void);
#if GW_P2_READY_PIN_NUMBER == 8U
void EXTI9_5_IRQHandler(void);
#else
void EXTI0_IRQHandler(void);
#endif
#endif
