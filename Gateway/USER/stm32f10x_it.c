#include "stm32f10x.h"
#include "stm32f10x_it.h"
#include "timebase.h"
#include "usart2_p1.h"
#include "records.h"
#include "spi2_p2.h"

void SysTick_Handler(void) { ++g_gateway_ms; }
void DMA1_Channel6_IRQHandler(void) { GatewayUart2_RxIRQ(); }
void DMA1_Channel7_IRQHandler(void) { GatewayUart2_TxIRQ(); }
void USART2_IRQHandler(void) { GatewayUart2_USARTIRQ(); }
void DMA1_Channel4_IRQHandler(void) { SPI2P2_RxIRQ(); }
void DMA1_Channel5_IRQHandler(void) { SPI2P2_TxIRQ(); }
void SPI2_IRQHandler(void) { SPI2P2_ErrorIRQ(); }
#if GW_P2_READY_PIN_NUMBER == 8U
void EXTI9_5_IRQHandler(void) { SPI2P2_ReadyIRQ(); }
#else
void EXTI0_IRQHandler(void) { SPI2P2_ReadyIRQ(); }
#endif

static void exception_stop(void)
{
    __disable_irq();
    g_gateway_records.fault_vector = SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk;
    Records_Fail(2U);
    GatewayUart2_Stop();
    SPI2P2_Stop();
    for (;;) { }
}
void NMI_Handler(void) { exception_stop(); }
void HardFault_Handler(void) { exception_stop(); }
void MemManage_Handler(void) { exception_stop(); }
void BusFault_Handler(void) { exception_stop(); }
void UsageFault_Handler(void) { exception_stop(); }
void SVC_Handler(void) { }
void DebugMon_Handler(void) { }
void PendSV_Handler(void) { }
void assert_failed(uint8_t *file, uint32_t line)
{
    g_gateway_records.assert_file = (uint32_t)file;
    g_gateway_records.assert_line = line;
    exception_stop();
}
