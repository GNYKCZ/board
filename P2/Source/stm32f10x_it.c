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
void DMA1_Channel4_IRQHandler(void) { RunEvents_Notify(); PeerSPI2_RxIRQ(); }
void DMA1_Channel5_IRQHandler(void) { RunEvents_Notify(); PeerSPI2_TxIRQ(); }
void SPI2_IRQHandler(void) { RunEvents_Notify(); PeerSPI2_ErrorIRQ(); }
void EXTI15_10_IRQHandler(void)
{ RunEvents_Notify();
    /* Both pending bits are serviced independently, even when they arrive together. */
    Transport_CS_IRQHandler();
    PeerSPI2_CSIRQ();
}
