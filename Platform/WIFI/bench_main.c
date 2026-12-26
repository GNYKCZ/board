#include "stm32f10x.h"
#include "bench_io.h"
#include "../../ESP32/BenchLink.h"
#include "stm32_bridge.h"
#include "../../Common/run_events.h"
#if WIFI_ROLE == 0
#include "gateway.h"
#include "records.h"
#include "spi1_m.h"
#include "usart1_debug.h"
#include "timebase.h"
#define MILLIS g_gateway_ms
static uint8_t startupDiscard[64];
#else
#include "board.h"
#include "peer_board.h"
#include "peer_service.h"
#include "peer_export.h"
#include "test_records.h"
#define MILLIS g_board.systick_ms
uint16_t PeerBoard_Microseconds(void) { return (uint16_t)TIM2->CNT; }
#if IP570_PEER_WIRED
#include "board_transport.h"
void PeerBoard_StopHardware(void) { Transport_Stop(); BridgeSPI_Stop(); }
#else
void PeerBoard_StopHardware(void) { BridgeSPI_Stop(); }
#endif
static uint32_t PeerBoard_CheckIdle(void)
{
    RCC_ClocksTypeDef clocks;
    RCC_GetClocksFreq(&clocks);
    g_board.hclk_hz=clocks.HCLK_Frequency;
    g_board.pclk1_hz=clocks.PCLK1_Frequency;
    g_board.pclk2_hz=clocks.PCLK2_Frequency;
    if (g_board.hclk_hz!=72000000U || g_board.pclk1_hz!=36000000U ||
        g_board.pclk2_hz!=72000000U || RCC_GetSYSCLKSource()!=8U ||
        RCC_GetFlagStatus(RCC_FLAG_HSERDY)==RESET) return BOARD_ERROR_CLOCK;
    if (TIM2->PSC!=71U || TIM2->ARR!=65535U || SysTick->LOAD!=71999U) return BOARD_ERROR_SYSTICK;
    return 0;
}
uint32_t PeerBoard_Init(void)
{
    SystemCoreClockUpdate();
    if (SystemCoreClock!=72000000U) return BOARD_ERROR_CLOCK;
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    RCC->AHBENR|=RCC_AHBENR_FLITFEN;
    RuntimeClock_Init();
    RCC->APB1ENR|=RCC_APB1ENR_TIM2EN;
    TIM2->CR1=0; TIM2->DIER=0; TIM2->PSC=71; TIM2->ARR=65535;
    TIM2->EGR=TIM_EGR_UG; TIM2->CNT=0; TIM2->SR=0; TIM2->CR1=TIM_CR1_CEN;
    if (SysTick_Config(SystemCoreClock/1000U)) return BOARD_ERROR_SYSTICK;
    NVIC_SetPriority(SysTick_IRQn,15U);
    return PeerBoard_CheckIdle();
}
#endif

static void pump(void)
{
#if WIFI_IRQ
    /* RX has a single owner and is consumed before rearming. TX alternates
     * so that preparing the next fragment overlaps the current DMA. */
    static uint8_t slots[2][BL_CELL],rx[BL_CELL];
    static unsigned slot,preview;
    static uint32_t last;
    static unsigned active,prepared;
    if (g_wifi_online && MILLIS-last>=20U) { WifiFail(42); return; }
    if (active) {
        enum BridgeState s=BridgeSPI_Poll((uint16_t)TIM2->CNT);
        if (s==BRIDGE_BUSY) return;
        if (s!=BRIDGE_DONE) { WifiFail(41); return; }
        WifiComplete(rx);
        active=0;
        if (g_wifi_fault) return;
        if (preview) slot^=1U;
        prepared=preview || !g_wifi_online;
        last=MILLIS;
    }
#if IP570_PEER_WIRED
    /* The original protocol has completed its final local TX. Drain the
     * already armed idle cell before serving blocking terminal diagnostics.
     * A 115200-baud status line can outlast the 5 ms SPI1 DMA watchdog. */
    if (g_peer_service.terminal && !g_peer_service.failure && !g_wifi_fault) {
        BridgeSPI_Stop();
        for (;;) PeerExport_Poll();
    }
#endif
    WifiDispatch();
    if (g_wifi_fault) return;
    if (!prepared) WifiPrepare(slots[slot]);
    if (BridgeSPI_Arm(slots[slot],rx,BL_CELL,5000U)<0) { WifiFail(43); return; }
    active=1;
    preview=WifiPreviewNext(slots[slot^1U]);
#else
    static uint8_t tx[64],rx[64];
    static unsigned active,prepared;
    static uint32_t last;
    if (active) {
        enum BridgeState s=BridgeSPI_Poll((uint16_t)TIM2->CNT);
        if (s==BRIDGE_BUSY) return;
        if (s!=BRIDGE_DONE) { WifiFail(41); return; }
        WifiComplete(rx);
        active=0;
        /* The DMA source is unchanged until the ESP answers our fixed SYNC. */
        prepared=!g_wifi_online;
        last=MILLIS;
    }
    WifiDispatch();
    if (g_wifi_fault) return;
    if (g_wifi_online && MILLIS-last>=20U) { WifiFail(42); return; }
    if (!prepared) { WifiPrepare(tx); prepared=1; }
    int started=BridgeSPI_Start(tx,rx,sizeof(tx),(uint16_t)TIM2->CNT,5000U);
    if (started<0) WifiFail(43);
    if (started>0) active=1;
#endif
}

int main(void)
{
#if WIFI_ROLE == 0
    Gateway_Init();
    if (g_gateway_records.status==GW_FAIL) WifiFail(44);
#else
    g_board.errors=Board_Init();
#if WIFI_REPLAY_WIZARD
    PeerExport_Enable();
#endif
    if (!g_board.errors) {
        g_board.field_self_test_errors=field_self_test();
        g_board.wire_self_test_errors=wire_self_test();
        if (g_board.field_self_test_errors) g_board.errors|=BOARD_ERROR_FIELD;
        if (g_board.wire_self_test_errors) g_board.errors|=BOARD_ERROR_WIRE;
    }
    if (g_board.errors) WifiFail(44);
    else { g_board.initialized=1; PeerService_Init(); }
#endif
    if (!g_wifi_fault && BridgeSPI_Init((enum BridgeBoard)WIFI_ROLE)) WifiFail(45);
    while (!g_wifi_fault) {
#if WIFI_REPLAY_WIZARD && WIFI_ROLE != 0
        /* When offline, PeerService_Poll cannot service a terminal startup failure. */
        if ((!g_peer_service.row && !g_peer_service.terminal) ||
            (!g_wifi_online && g_peer_service.terminal)) PeerExport_Poll();
#endif
        pump();
        if (!g_wifi_online) {
#if WIFI_ROLE == 0
            /* M may already be polling while the operator pairs the modules.
             * Do not advance the protocol or fill its four-frame IRQ ring. */
            (void)GmTake(startupDiscard);
#if WIFI_REPLAY_WIZARD
            USART1Debug_Poll();
#endif
#endif
            continue;
        }
#if WIFI_ROLE == 0
        Records_MetricMax(GW_METRIC_IRQ_POLL,RunEvents_TakeLatency());
        (void)Gateway_Poll();
#else
        test_records_metric_max(&g_test_records,PEER_METRIC_IRQ_POLL,RunEvents_TakeLatency(),g_peer_service.row+1U);
        (void)PeerService_Poll();
#endif
    }
#if IP570_PEER_WIRED
    Transport_Stop();
#endif
    BridgeSPI_Stop();
#if WIFI_ROLE == 0
    GmStop();
    WifiFreezeFaultRecords();
    for (;;) USART1Debug_Poll();
#else
    g_board.initialized=0;
    WifiFreezeFaultRecords();
    for (;;) PeerExport_Poll();
#endif
}
