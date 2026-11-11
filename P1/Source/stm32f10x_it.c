#include "board.h"
#include "board_transport.h"
#include "peer_spi2.h"
#include "usart2_p1.h"
#define RUN_EVENTS_DEFINE
#include "../../Common/run_events.h"

void SysTick_Handler(void) { RuntimeClock_WallTick(); ++g_board.systick_ms; ++g_run_event_epoch; }
void NMI_Handler(void) { Board_Fault(2U); }
void HardFault_Handler(void) { Board_Fault(3U); }
void MemManage_Handler(void) { Board_Fault(4U); }
void BusFault_Handler(void) { Board_Fault(5U); }
void UsageFault_Handler(void) { Board_Fault(6U); }
void SVC_Handler(void) { }
void DebugMon_Handler(void) { }
void PendSV_Handler(void) { }
void DMA1_Channel2_IRQHandler(void) { RunEvents_Notify(); Transport_DMA_IRQHandler(2U); }
void DMA1_Channel3_IRQHandler(void) { RunEvents_Notify(); Transport_DMA_IRQHandler(3U); }
void SPI1_IRQHandler(void) { RunEvents_Notify(); Transport_SPI_IRQHandler(); }
void DMA1_Channel6_IRQHandler(void) { RunEvents_Notify(); GatewayUart2_RxIRQ(); }
void DMA1_Channel7_IRQHandler(void) { RunEvents_Notify(); GatewayUart2_TxIRQ(); }
void USART2_IRQHandler(void) { RunEvents_Notify(); GatewayUart2_USARTIRQ(); }
void EXTI0_IRQHandler(void) { RunEvents_Notify(); Transport_Ready_IRQHandler(); }
