/* Last modified: 2026-11-06 09:50 +08:00. Add opt-in P25519 cycle probe on the experiment branch. */
#include "board.h"
#include "oled.h"
#include "field.h"
#include "wire.h"
#include "board_transport.h"
#include "test_records.h"
#include "peer_service.h"

#if defined(P25519_CYCLE_BENCH)
void p255_bench_run(void);
#endif

int main(void)
{
    uint32_t init_result=Board_Init();
#if defined(P25519_CYCLE_BENCH)
    if (init_result==0U) { p255_bench_run(); }
    for (;;) { __WFI(); }
#else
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
        Transport_Init();
        PeerService_Init();
    }
    for (;;) {
        int work=0;
        if (g_board.initialized) {
            work=PeerService_Poll();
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
        if (!work) { __WFI(); }
    }
#endif
}
