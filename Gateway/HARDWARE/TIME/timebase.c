#include "timebase.h"
#include "stm32f10x.h"
volatile uint32_t g_gateway_ms;
int Timebase_Init(void)
{
    g_gateway_ms = 0U;
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    TIM2->CR1 = 0U; TIM2->DIER = 0U;
    TIM2->PSC = 71U; TIM2->ARR = 65535U;
    TIM2->EGR = TIM_EGR_UG; TIM2->CNT = 0U; TIM2->SR = 0U;
    TIM2->CR1 = TIM_CR1_CEN;
    if (SysTick_Config(SystemCoreClock / 1000U) != 0U) { return -1; }
    NVIC_SetPriority(SysTick_IRQn, 15U);
    return 0;
}
uint16_t Timebase_Microseconds(void) { return (uint16_t)TIM2->CNT; }
