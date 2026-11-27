/* Last modified: 2026-11-06 22:05:43 UTC+8. M127 finite 4096-step runtime and preparation port. */
/* Last modified: 2026-11-05 22:45 +08:00. SPI1 2.25 MHz from P1; duplex, local records, bounded lookahead; 4 KiB stack. */
#include "board.h"
#include "oled.h"
#include "field.h"
#include "wire.h"
#include "board_transport.h"
#include "test_records.h"
#include "peer_service.h"
#include "peer_export.h"
#include "../../Common/run_events.h"

int main(void)
{
    uint32_t init_result=Board_Init();
#if BOARD_OLED_ENABLED
    OLED_ShowBootRole();
#endif
    if (init_result==0U) {
        g_board.errors=Board_CheckIdleConfiguration();
        g_board.field_self_test_errors=field_self_test();
        g_board.wire_self_test_errors=wire_self_test();
        if (g_board.field_self_test_errors) { g_board.errors|=BOARD_ERROR_FIELD; }
        if (g_board.wire_self_test_errors) { g_board.errors|=BOARD_ERROR_WIRE; }
        if (g_board.errors) { g_board.initialized=0U; }
    }
    if (g_board.initialized) {
#if LIVE52_INVENTORY_TRACE
        PeerExport_Enable();
#endif
        Transport_Init();
        PeerService_Init();
    }
    for (;;) {
        uint32_t observed = g_run_event_epoch;
        int work=0;
        test_records_metric_max(&g_test_records, PEER_METRIC_IRQ_POLL, RunEvents_TakeLatency(), g_peer_service.row+1U);
        if (g_board.initialized) {
            work=PeerService_Poll();
#if LIVE52_INVENTORY_TRACE
            work|=PeerExport_InventoryPoll();
#endif
        }
#if BOARD_OLED_ENABLED
        if (!g_board.initialized) {
            unsigned bit=0U;
            while (bit<10U && !(g_board.errors & (1UL<<bit))) { ++bit; }
            OLED_RequestStatus(TEST_FAIL,900U+bit);
        } else if (g_peer_service.terminal) {
            OLED_RequestStatus(g_peer_service.failure?TEST_FAIL:test_records_status(&g_test_records),g_peer_service.failure);
        } else if (BOARD_OLED_LIVE_STATUS) {
            OLED_RequestStatus(g_peer_service.boot_state==6U?5U:1U,
                               g_peer_service.boot_state==6U?g_peer_service.row:g_peer_service.boot_state);
        }
        OLED_StatusPoll();
#endif
        RunEvents_Idle(observed, work);
    }
}
