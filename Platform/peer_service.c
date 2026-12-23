#include "peer_service.h"
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
#include "board.h"
#include "board_transport.h"
#include "peer_board.h"
#include "peer_spi2.h"
#include "test_records.h"
#include "r3_v45_types.h"
#if BOARD_ROLE_P1
#include "usart2_p1.h"
#endif
#include "../Build/r3_v45/peer_fixture.inc"
#include <string.h>

volatile PeerServiceDiagnostics g_peer_service;
R3PeerState g_r3_peer;

static uint8_t r3_gw_io_busy, r3_spi_io_busy;
#if BOARD_ROLE_P1
static uint8_t r3_p1_rx_prearmed, r3_uart_ready;
static uint32_t r3_tx_done_ms;
#endif

#if LIVE52_BENCH
static void r3_bench_uart1_hex32(uint32_t v)
{
    static const char hx[] = "0123456789ABCDEF";
    int shift;
    for (shift = 28; shift >= 0; shift -= 4) {
        while (!(USART1->SR & USART_SR_TXE)) { }
        USART1->DR = (uint8_t)hx[(v >> shift) & 15U];
    }
}
static void r3_bench_uart1_puts(const char *s)
{
    while (*s) {
        while (!(USART1->SR & USART_SR_TXE)) { }
        USART1->DR = (uint8_t)(*s++);
    }
}
static void r3_bench_dump_fail(int8_t err)
{
    GPIO_InitTypeDef pin;
    USART_InitTypeDef u;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);
    GPIO_StructInit(&pin);
    pin.GPIO_Pin = GPIO_Pin_9;
    pin.GPIO_Mode = GPIO_Mode_AF_PP;
    pin.GPIO_Speed = GPIO_Speed_10MHz;
    GPIO_Init(GPIOA, &pin);
    USART_DeInit(USART1);
    USART_StructInit(&u);
    u.USART_BaudRate = 115200U;
    USART_Init(USART1, &u);
    USART_Cmd(USART1, ENABLE);
    r3_bench_uart1_puts(BOARD_ROLE_P1 ? "P1 FAIL err=" : "P2 FAIL err=");
    r3_bench_uart1_hex32((uint32_t)(int32_t)err);
    r3_bench_uart1_puts(" ph="); r3_bench_uart1_hex32(g_r3_peer.phase);
    r3_bench_uart1_puts(" fc="); r3_bench_uart1_hex32(g_r3_peer.frag_cursor);
    r3_bench_uart1_puts(" st="); r3_bench_uart1_hex32(g_r3_peer.step);
#if !BOARD_ROLE_P1
    r3_bench_uart1_puts(" s2st="); r3_bench_uart1_hex32(g_peer_spi2.state);
    r3_bench_uart1_puts(" s2er="); r3_bench_uart1_hex32(g_peer_spi2.error);
    r3_bench_uart1_puts(" s2rx="); r3_bench_uart1_hex32(g_peer_spi2.received);
    {
        const uint8_t *d = PeerSPI2_Data();
        uint32_t w0 = ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3];
        uint32_t w1 = ((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16) | ((uint32_t)d[6] << 8) | d[7];
        r3_bench_uart1_puts(" h0="); r3_bench_uart1_hex32(w0);
        r3_bench_uart1_puts(" h1="); r3_bench_uart1_hex32(w1);
    }
#else
    r3_bench_uart1_puts(" uer="); r3_bench_uart1_hex32(g_gateway_uart_error);
    r3_bench_uart1_puts(" urx="); r3_bench_uart1_hex32(g_gateway_uart_rx_received);
#endif
    r3_bench_uart1_puts("\r\n");
    while (!(USART1->SR & USART_SR_TC)) { }
}
#endif

static void r3_service_fail(int8_t err)
{
#if LIVE52_BENCH
    r3_bench_dump_fail(err);
#endif
    r3_peer_abort(&g_r3_peer, err);
    Transport_Stop();
#if BOARD_ROLE_P1
    GatewayUart2_Stop();
    r3_p1_rx_prearmed = 0U;
#else
    PeerSPI2_Stop();
#endif
    r3_gw_io_busy = 0U;
    r3_spi_io_busy = 0U;
    g_peer_service.failure = (unsigned)(-err);
    g_peer_service.terminal = 1U;
    g_peer_service.phase = g_r3_peer.phase;
}

static size_t r3_expected_gw_rx_len(const R3PeerState *st)
{
    switch (st->phase) {
    case R3_PEER_S0_WAIT_GAMMA_U2:
        return R3_FRAME_HDR_BYTES + 4U * FIELD_BYTES + R3_FRAME_CRC_BYTES;
    case R3_PEER_S05_WAIT_INIT:
        if (!st->got_s05_init) { return R3_FRAME_HDR_BYTES + FIELD_BYTES + R3_FRAME_CRC_BYTES; }
        if (st->party == 1U && st->warm_start && !st->got_s05_warm) {
            return R3_FRAME_HDR_BYTES + 4U * FIELD_BYTES + R3_FRAME_CRC_BYTES;
        }
        return R3_MAX_FRAME_BYTES;
    case R3_PEER_R3_WAIT_FM:
        return R3_FRAME_HDR_BYTES + R3_NM * FIELD_BYTES + R3_FRAME_CRC_BYTES;
    case R3_PEER_R6_WAIT_FB:
        if (st->step == st->total_steps) { return R3_FRAME_HDR_BYTES + R3_FRAME_CRC_BYTES; }
        if (st->party == 0U) { return R3_FRAME_HDR_BYTES + FIELD_BYTES + R3_FRAME_CRC_BYTES; }
        if (!st->got_r6_fb) { return R3_FRAME_HDR_BYTES + 4U * FIELD_BYTES + R3_FRAME_CRC_BYTES; }
        if (!st->got_r6_fa) { return R3_FRAME_HDR_BYTES + FIELD_BYTES + R3_FRAME_CRC_BYTES; }
        return R3_MAX_FRAME_BYTES;
    default:
        return 0U;
    }
}

static int r3_gw_start_rx(size_t expected_len)
{
#if BOARD_ROLE_P1
    if (GatewayUart2_Receive(g_client_rx, (uint16_t)expected_len) != 0) { return -1; }
#else
    (void)expected_len;
    if (PeerSPI2_Receive() != 0) { return -1; }
#endif
    r3_gw_io_busy = 1U;
    return 0;
}

static int r3_gw_start_tx(size_t tx_len, size_t prearm_rx_len)
{
#if BOARD_ROLE_P1
    r3_p1_rx_prearmed = 0U;
    if (prearm_rx_len != 0U) {
        if (GatewayUart2_Receive(g_client_rx, (uint16_t)prearm_rx_len) != 0) { return -1; }
        r3_p1_rx_prearmed = 1U;
    }
    if (GatewayUart2_Send(g_client_tx, (uint16_t)tx_len) != 0) { return -1; }
#else
    (void)prearm_rx_len;
    if (PeerSPI2_Send(g_client_tx, tx_len) != 0) { return -1; }
#endif
    r3_gw_io_busy = 2U;
    return 0;
}

void PeerService_Init(void)
{
    int rc;
    memset((void *)&g_peer_service, 0, sizeof(g_peer_service));
    r3_gw_io_busy = 0U;
    r3_spi_io_busy = 0U;
#if BOARD_ROLE_P1
    r3_p1_rx_prearmed = 0U;
    r3_uart_ready = 0U;
    r3_tx_done_ms = 0U;
#endif
    rc = r3_peer_init(&g_r3_peer, BOARD_ROLE_P1 ? 0U : 1U, (uint16_t)R3_STEPS_DEFAULT,
                      &r3_peer_delta_share, r3_peer_key,
                      r3_peer_M_share, r3_peer_gamma_M_share);
    if (rc != R3_OK) {
        r3_service_fail((int8_t)rc);
        return;
    }
#if BOARD_ROLE_P1
    /* Defer GatewayUart2_Init() until Stage 0.2 completes so G reset glitches cannot fault RXNE/FE. */
    GatewayUart2_Stop();
#else
    if (PeerSPI2_Init() != 0) { r3_service_fail(R3_ERR_ORDER); return; }
#endif
    g_peer_service.phase = g_r3_peer.phase;
    g_peer_service.boot_state = 1U;
}

int PeerService_Poll(void)
{
    size_t out_len = 0U;
    int rc;

    Transport_Poll();
    if (g_r3_peer.phase == R3_PEER_DONE || g_r3_peer.phase == R3_PEER_ABORTED) {
        g_peer_service.terminal = 1U;
        g_peer_service.phase = g_r3_peer.phase;
        return 0;
    }

    /* 1. Handle in-flight SPI1 peer-to-peer DMA (Stage 0.2, Round 1, Round 4). */
    if (r3_spi_io_busy) {
        uint32_t st = g_transport[TRANSPORT_SPI].state;
        if (st == TRANSPORT_ACTIVE) { return 1; }
        if (st == TRANSPORT_ARMED) { return 0; }
        r3_spi_io_busy = 0U;
        if (st == TRANSPORT_DONE) {
            size_t rx_n = g_transport[TRANSPORT_SPI].transferred;
            (void)Transport_Release(TRANSPORT_SPI);
            ++g_peer_service.frames;
            if (g_r3_peer.phase == R3_PEER_S0_EXCHANGE_E) {
                rc = r3_peer_s0_recv_e_frag(&g_r3_peer, g_spi_rx, rx_n, 1);
            } else if (g_r3_peer.phase == R3_PEER_R1_EXCHANGE_F) {
                rc = r3_peer_r1_recv_fobs(&g_r3_peer, g_spi_rx, rx_n, 1);
            } else {
                rc = r3_peer_r4_recv_o(&g_r3_peer, g_spi_rx, rx_n, 1);
            }
        } else {
            Transport_Stop();
            if (g_r3_peer.phase == R3_PEER_S0_EXCHANGE_E) {
                rc = r3_peer_s0_recv_e_frag(&g_r3_peer, NULL, 0U, 0);
            } else if (g_r3_peer.phase == R3_PEER_R1_EXCHANGE_F) {
                rc = r3_peer_r1_recv_fobs(&g_r3_peer, NULL, 0U, 0);
            } else {
                rc = r3_peer_r4_recv_o(&g_r3_peer, NULL, 0U, 0);
            }
        }
        if (rc != R3_OK) { r3_service_fail((int8_t)rc); }
        g_peer_service.phase = g_r3_peer.phase;
        return 1;
    }

    /* 2. Handle in-flight Gateway DMA (USART2 on P1, SPI2 on P2). */
    if (r3_gw_io_busy == 1U) {
        const uint8_t *rx_buf = NULL;
        size_t rx_n = 0U;
#if BOARD_ROLE_P1
        if (g_gateway_uart_error != GW_UART_OK) { r3_service_fail(R3_ERR_CRC); return 1; }
        if (g_gateway_uart_rx != GW_UART_DONE) { return 0; }
        rx_buf = g_client_rx;
        rx_n = g_gateway_uart_rx_received;
#else
        if (g_peer_spi2.state == PEER_SPI2_FAULT) {
            if (g_r3_peer.phase == R3_PEER_S0_WAIT_GAMMA_U2 && g_r3_peer.frag_cursor == 0U) {
                (void)PeerSPI2_Init();
                r3_gw_io_busy = 0U;
                return 1;
            }
            r3_service_fail(R3_ERR_CRC);
            return 1;
        }
        if (g_peer_spi2.state != PEER_SPI2_DONE) { return 0; }
        rx_buf = PeerSPI2_Data();
        rx_n = g_peer_spi2.received;
#endif
        r3_gw_io_busy = 0U;
        if (g_r3_peer.phase == R3_PEER_S0_WAIT_GAMMA_U2) {
            rc = r3_peer_s0_recv_gamma_u2(&g_r3_peer, rx_buf, rx_n);
        } else if (g_r3_peer.phase == R3_PEER_S05_WAIT_INIT) {
            rc = r3_peer_s05_recv(&g_r3_peer, rx_buf, rx_n);
        } else if (g_r3_peer.phase == R3_PEER_R3_WAIT_FM) {
            rc = r3_peer_r3_recv_fm_and_suffix(&g_r3_peer, rx_buf, rx_n);
        } else {
            rc = r3_peer_r6_recv_and_commit(&g_r3_peer, rx_buf, rx_n);
        }
#if !BOARD_ROLE_P1
        (void)PeerSPI2_Release();
#endif
        if (rc != R3_OK) { r3_service_fail((int8_t)rc); }
        g_peer_service.row = g_r3_peer.step;
        g_peer_service.phase = g_r3_peer.phase;
        if (g_r3_peer.step >= 1U) { g_peer_service.boot_state = 6U; }
        return 1;
    }
    if (r3_gw_io_busy == 2U) {
#if BOARD_ROLE_P1
        if (g_gateway_uart_error != GW_UART_OK) { r3_service_fail(R3_ERR_CRC); return 1; }
        if (g_gateway_uart_tx != GW_UART_DONE) { return 0; }
        r3_tx_done_ms = g_board.systick_ms;
        if (r3_p1_rx_prearmed) {
            r3_p1_rx_prearmed = 0U;
            r3_gw_io_busy = 1U;
            return 1;
        }
#else
        if (g_peer_spi2.state == PEER_SPI2_FAULT) { r3_service_fail(R3_ERR_CRC); return 1; }
        if (g_peer_spi2.state != PEER_SPI2_DONE) { return 0; }
        (void)PeerSPI2_Release();
#endif
        r3_gw_io_busy = 0U;
        return 1;
    }

    /* 3. Kick off next phase action. */
    switch (g_r3_peer.phase) {
    case R3_PEER_S0_WAIT_GAMMA_U2:
    case R3_PEER_S05_WAIT_INIT:
    case R3_PEER_R3_WAIT_FM:
    case R3_PEER_R6_WAIT_FB:
        if (r3_gw_start_rx(r3_expected_gw_rx_len(&g_r3_peer)) != 0) {
            r3_service_fail(R3_ERR_ORDER);
        }
        return 1;

    case R3_PEER_S0_EXCHANGE_E:
        if (g_r3_peer.peer_missing) {
            rc = r3_peer_s0_recv_e_frag(&g_r3_peer, NULL, 0U, 0);
            if (rc != R3_OK) { r3_service_fail((int8_t)rc); }
            g_peer_service.phase = g_r3_peer.phase;
            return 1;
        }
        rc = r3_peer_s0_build_e_frag(&g_r3_peer, g_r3_peer.frag_cursor,
                                     g_spi_tx, BOARD_SPI_BUFFER_SIZE, &out_len);
        if (rc != R3_OK ||
            Transport_SPI_Arm((uint16_t)out_len, g_r3_peer.frag_cursor == 0U ? 30000U : 500U) != 0) {
            r3_service_fail((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER));
            return 1;
        }
        r3_spi_io_busy = 1U;
        return 1;

    case R3_PEER_S0_SEND_SIGMA0: {
        size_t prearm = 0U;
#if BOARD_ROLE_P1
        if (!r3_uart_ready) {
            if (GatewayUart2_Init() != 0) { r3_service_fail(R3_ERR_ORDER); return 1; }
            r3_uart_ready = 1U;
        }
        if (g_r3_peer.frag_cursor > 0U &&
            (uint32_t)(g_board.systick_ms - r3_tx_done_ms) < 2U) {
            return 0;
        }
#endif
        rc = r3_peer_s0_build_sigma0_frag(&g_r3_peer, g_r3_peer.frag_cursor,
                                          g_client_tx, BOARD_DMA_BUFFER_SIZE, &out_len);
        if (rc == R3_OK && g_r3_peer.phase == R3_PEER_S05_WAIT_INIT) {
            prearm = r3_expected_gw_rx_len(&g_r3_peer);
        }
        if (rc != R3_OK || r3_gw_start_tx(out_len, prearm) != 0) {
            r3_service_fail((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER));
        }
        return 1;
    }

    case R3_PEER_R1_EXCHANGE_F:
        rc = r3_peer_r1_build_fobs(&g_r3_peer, g_spi_tx, BOARD_SPI_BUFFER_SIZE, &out_len);
        if (rc != R3_OK || Transport_SPI_Arm((uint16_t)out_len, 8U) != 0) {
            r3_service_fail((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER));
            return 1;
        }
        r3_spi_io_busy = 1U;
        return 1;

    case R3_PEER_R2_SEND_SIGMAF:
        rc = r3_peer_r2_build_sigmaf_and_prefix(&g_r3_peer, g_client_tx, BOARD_DMA_BUFFER_SIZE, &out_len);
        if (rc != R3_OK || r3_gw_start_tx(out_len, r3_expected_gw_rx_len(&g_r3_peer)) != 0) {
            r3_service_fail((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER));
        }
        return 1;

    case R3_PEER_R4_EXCHANGE_O:
        rc = r3_peer_r4_build_o(&g_r3_peer, g_spi_tx, BOARD_SPI_BUFFER_SIZE, &out_len);
        if (rc != R3_OK || Transport_SPI_Arm((uint16_t)out_len, 6U) != 0) {
            r3_service_fail((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER));
            return 1;
        }
        r3_spi_io_busy = 1U;
        return 1;

    case R3_PEER_R5_SEND_VERIFY:
        rc = r3_peer_r5_build_verify(&g_r3_peer, g_client_tx, BOARD_DMA_BUFFER_SIZE, &out_len);
        if (rc != R3_OK || r3_gw_start_tx(out_len, r3_expected_gw_rx_len(&g_r3_peer)) != 0) {
            r3_service_fail((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER));
        }
        return 1;

    default:
        return 0;
    }
}
#else
/* Last modified: 2026-11-07 22:01:13 UTC+8. */
#include "peer_service.h"
#include "board.h"
#include "board_transport.h"
#include "peer_board.h"
#include "peer_spi2.h"
#include "peer_export.h"
#include "round_runtime.h"
#include "p2_client.h"
#include "test_records.h"
#include "p1_link.h"
#include "session_wire.h"
#include "usart2_p1.h"
#include "../Common/inventory_trace.h"
#if THREE_BOARD_IP570_STATE3 && BOARD_ROLE_P1
#include "drive_correction_seed.h"
#endif
#include <string.h>
#if THREE_BOARD_IP570_BDF2
#include "peer_profile_ip570_drive3_bdf2.inc"
#elif THREE_BOARD_IP570_VENDOR_AUG
#include "peer_profile_ip570_drive3_vendor_aug.inc"
#elif THREE_BOARD_IP570_S0
#include "peer_profile_ip570_drive3_s0.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH == 8
#if LIVE52_RECEIPT
#include "../Build/receipt/peer.inc"
#else
#include "peer_profile_ip570_drive3_m_netdrive_qx26480.inc"
#endif
#elif THREE_BOARD_IP570_VENDOR_MATCH == 7
#include "peer_profile_ip570_drive3_m_netdrive_qx22500.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH == 6
#include "peer_profile_ip570_drive3_m_netdrive.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH == 5
#include "peer_profile_ip570_drive3_vendor_match_qx22000_request_only_r4.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH == 4
#include "peer_profile_ip570_drive3_vendor_match_qx22000_request_only_obs24.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH == 3
#include "peer_profile_ip570_drive3_vendor_match_qx22000_request_only.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH == 2
#include "peer_profile_ip570_drive3_vendor_match_qx22000.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH
#include "peer_profile_ip570_drive3_vendor_match.inc"
#elif THREE_BOARD_IP570_QOMEGA400_S4
#include "peer_profile_ip570_drive3_qomega400_s4.inc"
#elif THREE_BOARD_IP570_S4
#include "peer_profile_ip570_drive3_s4.inc"
#elif THREE_BOARD_IP570_QX20000
#include "peer_profile_ip570_drive3_qx20000.inc"
#elif THREE_BOARD_IP570_QX24000_R32
#include "peer_profile_ip570_drive3_qx24000_r32.inc"
#elif THREE_BOARD_IP570_QX38000
#include "peer_profile_ip570_drive3_qx38000.inc"
#elif THREE_BOARD_IP570_STATE3
#include "peer_profile_ip570_drive3.inc"
#elif THREE_BOARD_IP570_DRIVE
#include "peer_profile_ip570_drive.inc"
#elif THREE_BOARD_IP570_SHADOW
#include "peer_profile_ip570_shadow.inc"
#elif THREE_BOARD_IP570
#include "peer_profile_ip570.inc"
#elif THREE_BOARD_LONG_RUN
#include "peer_profile_long.inc"
#else
#include "peer_profile.inc"
#endif

enum { HELLO, SEED, PREFIX1, PREFIX2, WAIT_INPUT, SUFFIX1, SUFFIX2,
       TRUNCATE, READY1, READY2, SNAPSHOT, WAIT_OUTPUT, FINISHED, WAIT_GATEWAY };
enum { UART_INPUT_RX=4, UART_BUSY,
       UART_OUTPUT_TX, UART_TERMINAL_RX, UART_TERMINAL_TX,
       UART_CORRECTION_RX, UART_CORRECTION_WAIT_PREFIX };
enum { SPI_COMMAND=0, SPI_STATUS_TX=3, SPI_RESULT_WAIT, SPI_RESULT_TX };
volatile PeerServiceDiagnostics g_peer_service;
#if IP570_SCHEDULE_REPLAY
PeerScheduleExport g_peer_schedule;

static void schedule_event(unsigned row, enum PeerScheduleEvent event)
{
    PeerScheduleRow *trace=&g_peer_schedule.trace[row%PEER_SCHEDULE_ROWS];
    if (!trace->flags || trace->row!=row) {
        trace->row=(uint16_t)row;
        trace->flags=0U;
    }
    trace->tick[event]=RuntimeClock_WallUs();
    trace->flags|=(uint16_t)(1U<<event);
}
#else
#define schedule_event(row,event) ((void)0)
#endif
static RoundRuntime runtime;
#if BOARD_ROLE_P1
static MaterialPool pool;
#if IP570_SCHEDULE_REPLAY
static unsigned material_staged;
#endif
static uint8_t pending_input[CLIENT_UART_INPUT_BYTES-2U];
#else
static P2Client client;
#if THREE_BOARD_IP570_STATE3
static unsigned drive_share_needed;
#endif
#endif
static FieldElement words[BOARD_ROLE_P1 ? SC_P1_WORDS : SC_UV_WORDS], own[5], ahead_prefix[SC_MATRIX_WORDS];
static unsigned ahead_prefix_count;
static WireSeedStream stream;
static unsigned seed_index, armed, round_active, seed_valid, seed_ahead;
static uint64_t seed_step;
static uint32_t round_started, waiting_started;
static uint32_t prefix_started_cycle, prefix_transfer_cycle;
#if !BOARD_ROLE_P1
static uint16_t peer_ended_us;
#endif
static size_t application_length;
static uint8_t boot_reply[BOOT_BYTES];
static uint64_t boot_epoch;
static uint32_t boot_last_sequence;
static unsigned boot_started;
#if THREE_BOARD_IP570_DRIVE
static uint8_t initial_parts[INIT_STATE_BYTES];
static unsigned initial_seen;
#if BOARD_ROLE_P1
static uint64_t initial_nonce;
static unsigned initial_reply_wait;
#endif
#endif
#if BOARD_ROLE_P1
static unsigned boot_reply_pending;
#else
static uint32_t boot_retry_ms;
#endif
static int prepare_runtime(void);
static void boot_reset(unsigned error);
static int boot_command(const uint8_t *data,size_t length);
#if !BOARD_ROLE_P1
static int listen_command(void) { return PeerSPI2_Listen(boot_reply); }
#endif

static void stop_links(void)
{
    Transport_Stop();
#if BOARD_ROLE_P1
    GatewayUart2_Stop();
#else
    PeerSPI2_Stop();
#endif
}
static void finish(unsigned reason)
{
    if (g_peer_service.terminal) { return; }
    g_peer_service.failure=reason;
    g_peer_service.terminal=1U;
    stop_links();
    if (reason) { test_records_fail(&g_test_records,reason); }
    runtime_abort(&runtime);
#if !BOARD_ROLE_P1
    p2_client_abort(&client);
#endif
    memset(&stream,0,sizeof(stream)); memset(words,0,sizeof(words)); memset(ahead_prefix,0,sizeof(ahead_prefix));
    InventoryTrace_End();
    g_peer_service.phase=FINISHED;
    PeerExport_Init();
}
static int load(FieldElement *out,const uint8_t *data,unsigned count)
{
    unsigned i;
    for (i=0U;i<count;++i) { if (field_from_bytes_be(out+i,data+i*FIELD_BYTES)!=FIELD_OK) { return -1; } }
    return 0;
}
static void init_seed(uint64_t step)
{
    seed_index=ahead_prefix_count=0U; seed_step=step; seed_valid=1U;
    (void)peer_seed_digest;
    (void)wire_seed_stream_init_id(&stream,peer_seed_key,step,BOARD_ROLE_P1?1U:2U);
}
static void start_seed(void)
{
    prefix_started_cycle=RuntimeClock_WallCycles();
#if IP570_SCHEDULE_REPLAY && BOARD_ROLE_P1
    material_staged=0U;
#endif
    if (!seed_valid || seed_step!=runtime.step) { init_seed(runtime.step); }
    seed_ahead=0U;
    g_peer_service.phase=SEED;
}
/* One bounded candidate, using words only after current U/V borrowing ended. */
static int seed_candidate(void)
{
    int result;
    uint32_t started_cycle=RuntimeClock_Cycles();
    unsigned count=BOARD_ROLE_P1?SC_P1_WORDS:SC_UV_WORDS;
    if (seed_index==count) { return 1; }
    result=wire_seed_field(&stream,&words[seed_index]);
    if (result<=0) {
        test_records_metric_max(&g_test_records,PEER_METRIC_SEED_SLICE,RuntimeClock_Cycles()-started_cycle, g_peer_service.row+1U);
        return result;
    }
    if (!IP570_SCHEDULE_B && seed_ahead && seed_index<SC_MATRIX_WORDS) {
        if (seed_index==0U) { schedule_event((unsigned)(seed_step-peer_first),PEER_SCHEDULE_MATRIX); }
        if (field_sub(&ahead_prefix[seed_index],&runtime.matrix[seed_index],&words[seed_index])!=0) { return -1; }
        ++ahead_prefix_count;
    }
    test_records_metric_max(&g_test_records,PEER_METRIC_SEED_SLICE,RuntimeClock_Cycles()-started_cycle, g_peer_service.row+1U);
    if (++seed_index!=count) { return 0; }
    schedule_event((unsigned)(seed_step-peer_first),PEER_SCHEDULE_MATERIAL);
    return 1;
}
static int seed_poll(void)
{
    int result=seed_candidate();
    if (result<0) { return -1; }
    if (!result) { return 0; }
#if BOARD_ROLE_P1
#if THREE_BOARD_IP570_DRIVE && !IP570_SCHEDULE_REPLAY
    if (g_peer_service.uart_phase==UART_CORRECTION_RX) { return 0; }
#endif
#if IP570_SCHEDULE_REPLAY
    if (!material_staged)
#endif
    {
        RuntimeCorrection correction;
        unsigned i;
        memcpy(correction.w,words+SC_UV_WORDS,sizeof(correction.w));
        for (i=0U;i<2U*SC_STATE;++i) { correction.masks[i/2U][i%2U]=words[SC_UV_WORDS+SC_ROWS+i]; }
        if (material_stage(&pool,peer_binding,runtime.step,&correction)!=0) { return -1; }
#if IP570_SCHEDULE_REPLAY
        material_staged=1U;
        schedule_event(g_peer_service.row,PEER_SCHEDULE_MATERIAL_ACCEPTED);
#endif
    }
#if IP570_SCHEDULE_REPLAY
    if (g_peer_service.uart_phase==UART_CORRECTION_RX) { return 0; }
    if (IP570_SCHEDULE_B && !g_peer_service.input_pending) {
        if (!boot_started) { g_peer_service.boot_state=BOOT_CONTROL_READY; }
        return 0;
    }
#endif
#elif THREE_BOARD_IP570_STATE3
    if (drive_share_needed) { return 0; }
    if (IP570_SCHEDULE_B && !g_peer_service.input_pending) {
        if (!boot_started) { g_peer_service.boot_state=BOOT_CONTROL_READY; }
        return 0;
    }
#endif
#if IP570_SCHEDULE_REPLAY
    if (g_peer_service.input_pending) { ++g_peer_service.prefix_after_input; }
    else { ++g_peer_service.prefix_before_input; }
#endif
    schedule_event(g_peer_service.row,PEER_SCHEDULE_PREFIX_BEGIN);
    if (ahead_prefix_count!=SC_MATRIX_WORDS) { schedule_event(g_peer_service.row,PEER_SCHEDULE_MATRIX); }
    if (runtime_start_cached(&runtime,runtime.step,words,words+SC_MATRIX_WORDS,g_spi_tx,WIRE_MAX_TX_BYTES,&application_length,
                             ahead_prefix_count==SC_MATRIX_WORDS?ahead_prefix:NULL)!=0) {
        return -1;
    }
    if (ahead_prefix_count==SC_MATRIX_WORDS) { ++g_peer_service.ahead_prefix_hits; }
    g_peer_service.phase=PREFIX1;
    return 0;
}
static unsigned sender(unsigned phase)
{
    return phase==PREFIX1 || phase==SUFFIX1 || phase==READY1?1U:2U;
}
static uint8_t tag(unsigned phase)
{
    if (phase==PREFIX1 || phase==PREFIX2) { return WIRE_PREFIX; }
    if (phase==SUFFIX1 || phase==SUFFIX2) { return WIRE_SUFFIX; }
    if (phase==TRUNCATE) { return WIRE_TRUNCATION; }
    return WIRE_READY;
}
static int begin_frame(void)
{
    unsigned phase=g_peer_service.phase, i, role=BOARD_ROLE_P1?1U:2U;
    size_t length;
    uint16_t crc;
    /* Only initialize bytes actually transmitted. */
    if (phase==HELLO) {
        uint64_t step=peer_first;
        g_spi_tx[0]=0x61U; g_spi_tx[1]=(uint8_t)role;
        for (i=9U;i>1U;--i) { g_spi_tx[i]=(uint8_t)step; step>>=8; }
        memcpy(g_spi_tx+10U,peer_manifest,32U);
        step=boot_epoch;
        for (i=50U;i>42U;--i) { g_spi_tx[i-1U]=(uint8_t)step; step>>=8; }
        length=50U;
    } else {
        uint8_t message=tag(phase);
        length=message==WIRE_PREFIX?WIRE_MAX_TX_BYTES:message==WIRE_SUFFIX?WIRE_HEADER_BYTES+2U*FIELD_BYTES:
               message==WIRE_TRUNCATION?WIRE_HEADER_BYTES+SC_STATE*FIELD_BYTES:WIRE_HEADER_BYTES;
        if (sender(phase)==role || phase==PREFIX1 || phase==SUFFIX1) {
            if ((message==WIRE_READY || message==WIRE_TRUNCATION) &&
                runtime_emit(&runtime,message,g_spi_tx,WIRE_MAX_TX_BYTES,&application_length)!=0) { return -1; }
            if (application_length!=length) { return -1; }
        } else { memset(g_spi_tx,0,length); }
    }
    crc=wire_crc16_ccitt_false(g_spi_tx,length);
    g_spi_tx[length]=(uint8_t)(crc>>8); g_spi_tx[length+1U]=(uint8_t)crc;
    if (phase==PREFIX1) { prefix_transfer_cycle=RuntimeClock_WallCycles(); }
    return Transport_SPI_Arm((uint16_t)(length+2U),!boot_started?30000U:1000U);
}
static int end_frame(void)
{
    unsigned phase=g_peer_service.phase, role=BOARD_ROLE_P1?1U:2U;
    size_t length=g_transport[TRANSPORT_SPI].transferred-2U;
    uint16_t crc=(uint16_t)((unsigned)g_spi_rx[length]<<8|g_spi_rx[length+1U]);
    if (crc!=wire_crc16_ccitt_false(g_spi_rx,length) || Transport_Release(TRANSPORT_SPI)!=0) { return -1; }
    ++g_peer_service.frames;
#if !BOARD_ROLE_P1
    peer_ended_us=PeerBoard_Microseconds();
#endif
    if (phase==HELLO) {
        uint64_t step=0U;
        unsigned i;
        for (i=2U;i<10U;++i) { step=(step<<8)|g_spi_rx[i]; }
        if (g_spi_rx[0]!=0x61U || g_spi_rx[1]!=3U-role || step!=peer_first ||
            memcmp(g_spi_rx+10U,peer_manifest,32U)!=0) { return -1; }
        step=0U;
        for (i=42U;i<50U;++i) { step=(step<<8)|g_spi_rx[i]; }
        if (step!=boot_epoch) { return -1; }
        g_peer_service.boot_state=BOOT_PEER_OK;
        g_peer_service.phase=WAIT_GATEWAY; return 0;
    }
    {
        uint8_t message=tag(phase);
        uint32_t started_cycle=RuntimeClock_Cycles();
        if (phase==PREFIX1) {
            test_records_metric_max(&g_test_records,PEER_METRIC_PREFIX_TRANSFER,RuntimeClock_WallCycles()-prefix_transfer_cycle, g_peer_service.row+1U);
        }
        if (phase==PREFIX1 || phase==SUFFIX1) {
            /* Both DMA directions complete: publish TX completion before RX. */
            if (runtime_sent(&runtime,message,runtime.step)!=0 ||
                runtime_peer(&runtime,g_spi_rx,length)!=0) { return -1; }
        } else if (sender(phase)==role) {
            if (runtime_sent(&runtime,message,runtime.step)!=0) { return -1; }
        } else if (runtime_peer(&runtime,g_spi_rx,length)!=0) { return -1; }
        if (phase==PREFIX1) {
            test_records_metric_max(&g_test_records,PEER_METRIC_PREFIX_CPU,RuntimeClock_Cycles()-started_cycle, g_peer_service.row+1U);
        }
    }
    if (phase==PREFIX1) {
        schedule_event(g_peer_service.row,PEER_SCHEDULE_PREFIX_END);
        test_records_metric_max(&g_test_records,PEER_METRIC_PREFIX_PREPARATION,RuntimeClock_WallCycles()-prefix_started_cycle, g_peer_service.row+1U);
        g_peer_service.phase=WAIT_INPUT;
        if (!boot_started) {
            g_peer_service.boot_state=THREE_BOARD_IP570_DRIVE?BOOT_CONTROL_READY:BOOT_PREPARED;
#if THREE_BOARD_IP570_DRIVE && BOARD_ROLE_P1
            if (initial_reply_wait) { initial_reply_wait=0; boot_reply_pending=1; }
#endif
        }
#if THREE_BOARD_IP570_DRIVE && BOARD_ROLE_P1
        if (g_peer_service.uart_phase==UART_CORRECTION_WAIT_PREFIX) {
#if !THREE_BOARD_IP570_STATE3
            if (GatewayUart2_Receive(g_client_rx,BOOT_BYTES)!=0) { return -1; }
#endif
            if (GatewayUart2_Send(g_client_tx,CLIENT_DRIVE_CORRECTION_ACK_BYTES)!=0) { return -1; }
            g_peer_service.uart_phase=UART_INPUT_RX;
        }
#endif
        g_peer_service.bound=1U;
        /* sc_open_prefix released current U/V. Reuse that buffer for next step,
           while DMA/online phases own their independent data and buffers. */
        if (g_peer_service.row+1U<THREE_RUN_STEPS) { init_seed(runtime.step+1U); seed_ahead=1U; }
    } else if (phase==SUFFIX1) { g_peer_service.phase=TRUNCATE; }
    else if (phase==READY2) {
        unsigned i;
        /* Export v5 retains four state slots for existing readers. */
        memset(own,0,sizeof(own));
        for (i=0U;i<SC_STATE;++i) { own[i]=runtime.state[i]; }
        own[4]=runtime.output;
#if BOARD_ROLE_P1
        if (runtime_emit(&runtime,WIRE_OUTPUT,g_client_tx,sizeof(g_client_tx),&application_length)!=0 ||
            application_length!=CLIENT_UART_RESULT_BYTES-2U || client_uart_seal(g_client_tx,CLIENT_UART_RESULT_BYTES)!=0 ||
            GatewayUart2_Receive(g_client_rx,
                IP570_SCHEDULE_REPLAY && g_peer_service.row+1U<THREE_RUN_STEPS ?
                CLIENT_DRIVE_CORRECTION_ACK_BYTES : BOOT_BYTES)!=0 ||
            GatewayUart2_Send(g_client_tx,CLIENT_UART_RESULT_BYTES)!=0) { return -1; }
        /* Arm the next request before publishing this result. G can receive our
         * last bit and send again before this main loop observes local TC. */
        g_peer_service.uart_phase=UART_OUTPUT_TX;
#else
        if (p2_client_publish(&client)!=0) { return -1; }
        g_peer_service.gateway_phase=SPI_RESULT_WAIT;
#endif
        g_peer_service.phase=WAIT_OUTPUT;
    } else { g_peer_service.phase=phase+1U; }
    return 0;
}
static int next_round(void)
{
    uint32_t elapsed=g_board.systick_ms-round_started;
    uint32_t started_cycle=RuntimeClock_Cycles();
    /* Local-only logging occurs after the output transport completed. */
    if (test_records_append_local(&g_test_records,peer_first+g_peer_service.row,own,
                                 runtime.state_version==peer_first+g_peer_service.row+1U)!=0) { return -1; }
    test_records_metric_max(&g_test_records,PEER_METRIC_RECORD,RuntimeClock_Cycles()-started_cycle, g_peer_service.row+1U);
    if (elapsed>g_peer_service.max_round_ms) { g_peer_service.max_round_ms=elapsed; }
    round_active=0U; waiting_started=g_board.systick_ms;
#if BOARD_ROLE_P1
    if (g_gateway_uart_rx!=GW_UART_ACTIVE && g_gateway_uart_rx!=GW_UART_DONE) { return -1; }
#endif
    if (++g_peer_service.row==THREE_RUN_STEPS) {
#if BOARD_ROLE_P1
        g_peer_service.uart_phase=UART_TERMINAL_RX;
#else
        if (test_records_finish(&g_test_records)!=0) { return -1; }
        finish(0U);
#endif
        return 0;
    }

#if BOARD_ROLE_P1
#if SC_DRIVE_NO_CORRECTION
    g_peer_service.uart_phase=UART_INPUT_RX;
#elif IP570_SCHEDULE_REPLAY
    g_peer_service.uart_phase=UART_CORRECTION_RX;
#elif THREE_BOARD_IP570_STATE3
    {
        FieldElement masks[SC_DRIVE_WORDS];
#if !LIVE52_RECEIPT
        unsigned i;
#endif
        if (!runtime_ready_to_start(&runtime) ||
            client_drive_masks(masks,drive_correction_seed,boot_epoch,runtime.step)!=0) { return -1; }
#if LIVE52_RECEIPT
        if (runtime_set_receipt(&runtime,runtime.step,masks)!=0) { return -1; }
#else
        for (i=0U;i<SC_STATE;++i) {
            if (field_add(&runtime.state[i],&runtime.state[i],&masks[i])!=FIELD_OK) { return -1; }
        }
#endif
        if (client_drive_ack_encode(g_client_tx,runtime.step,boot_epoch)!=0) { return -1; }
        g_peer_service.uart_phase=UART_CORRECTION_WAIT_PREFIX;
    }
#elif THREE_BOARD_IP570_DRIVE
    g_peer_service.uart_phase=UART_CORRECTION_RX;
#else
    g_peer_service.uart_phase=UART_INPUT_RX;
#endif
#else
#if THREE_BOARD_IP570_STATE3
#if SC_DRIVE_NO_CORRECTION
    drive_share_needed=0U;
#else
    drive_share_needed=1U;
#endif
#endif
    started_cycle=RuntimeClock_Cycles();
    if (p2_client_prepare_measurement(&client,runtime.step)!=0) { return -1; }
    test_records_metric_max(&g_test_records,PEER_METRIC_MEASUREMENT,RuntimeClock_Cycles()-started_cycle, g_peer_service.row+1U);
    if (listen_command()!=0) { return -1; }
    g_peer_service.gateway_phase=SPI_COMMAND;
#endif
    start_seed();
    return 0;
}

#if BOARD_ROLE_P1
static int uart_poll(void)
{
    unsigned state=g_peer_service.uart_phase;
    if (state==UART_OUTPUT_TX && g_gateway_uart_tx==GW_UART_DONE) {
        if (runtime_sent(&runtime,WIRE_OUTPUT,runtime.step)!=0 || next_round()!=0) { return -1; }
        return 1;
    }
    if (state==UART_TERMINAL_TX && g_gateway_uart_tx==GW_UART_DONE) {
        if (test_records_finish(&g_test_records)!=0) { return -1; }
        finish(0U); return 1;
    }
    if (!boot_started && boot_reply_pending && g_gateway_uart_tx!=GW_UART_ACTIVE) {
        memcpy(g_client_tx,boot_reply,BOOT_BYTES);
        if (GatewayUart2_Send(g_client_tx,BOOT_BYTES)!=0) { return -1; }
        boot_reply_pending=0U;
        return 1;
    }
    if (g_gateway_uart_rx!=GW_UART_DONE) { return 0; }
#if IP570_SCHEDULE_REPLAY
    if (state==UART_CORRECTION_RX) {
        FieldElement masks[SC_STATE];
        unsigned i;
        if (!runtime_ready_to_start(&runtime) ||
            client_drive_ack_encode(g_client_tx,runtime.step,boot_epoch)!=0 ||
            memcmp(g_client_tx,g_client_rx,CLIENT_DRIVE_CORRECTION_ACK_BYTES)!=0 ||
            client_drive_masks(masks,drive_correction_seed,boot_epoch,runtime.step)!=0) { return -1; }
        for (i=0U;i<SC_STATE;++i) {
            if (field_add(&runtime.state[i],&runtime.state[i],&masks[i])!=FIELD_OK) { return -1; }
        }
        schedule_event(g_peer_service.row,PEER_SCHEDULE_STATE);
        if (GatewayUart2_Receive(g_client_rx,BOOT_BYTES)!=0) { return -1; }
        if (IP570_SCHEDULE_B) {
            if (GatewayUart2_Send(g_client_tx,CLIENT_DRIVE_CORRECTION_ACK_BYTES)!=0) { return -1; }
            g_peer_service.uart_phase=UART_INPUT_RX;
        } else {
            g_peer_service.uart_phase=UART_CORRECTION_WAIT_PREFIX;
        }
        return 1;
    }
#elif THREE_BOARD_IP570_DRIVE && !THREE_BOARD_IP570_STATE3
    if (state==UART_CORRECTION_RX) {
        int32_t delta_q16, r_delta_q16, correction[4];
        unsigned i;
        if (!runtime_ready_to_start(&runtime) ||
            client_drive_correction_decode(g_client_rx,runtime.step,boot_epoch,&delta_q16,&r_delta_q16)!=0) { return -1; }
        client_drive_state_correction(delta_q16,r_delta_q16,correction);
        /* Applying the public correction to one share changes their sum. */
        for (i=0U;i<SC_STATE;++i) {
            FieldElement delta;
            if (field_from_i64(&delta,correction[i])!=0 ||
                field_add(&runtime.state[i],&runtime.state[i],&delta)!=0) { return -1; }
        }
        memcpy(g_client_tx,g_client_rx,CLIENT_DRIVE_CORRECTION_ACK_BYTES-2U);
        g_client_tx[0]=CLIENT_DRIVE_CORRECTION_ACK;
        if (client_uart_seal(g_client_tx,CLIENT_DRIVE_CORRECTION_ACK_BYTES)!=0) { return -1; }
        g_peer_service.uart_phase=UART_CORRECTION_WAIT_PREFIX;
        return 1;
    }
#endif
    if (!boot_started && (g_client_rx[0]==BOOT_REQUEST || (g_client_rx[0]>=INIT_P1 && g_client_rx[0]<=INIT_P2_HI) || g_peer_service.boot_state<BOOT_PREPARED)) {
        (void)boot_command(g_client_rx,BOOT_BYTES);
        if (GatewayUart2_Receive(g_client_rx,BOOT_BYTES)!=0) { return -1; }
        return 1;
    }
    if (state==UART_INPUT_RX && !g_peer_service.input_pending) {
#if THREE_BOARD_IP570_DRIVE
        if (!boot_started && g_peer_service.boot_state!=BOOT_CONTROL_READY) { return -1; }
#endif
        if (client_uart_check(g_client_rx,CLIENT_UART_INPUT_BYTES)!=0 || g_client_rx[0]!=WIRE_INPUT) { return -1; }
        memcpy(pending_input,g_client_rx,sizeof(pending_input));
        schedule_event(g_peer_service.row,PEER_SCHEDULE_INPUT);
        boot_started=1U; g_peer_service.boot_state=BOOT_RUNNING;
        g_peer_service.uart_phase=UART_BUSY;
        g_peer_service.input_pending=1U; round_active=1U; round_started=g_board.systick_ms;
        return 1;
    }
    if (state==UART_TERMINAL_RX) {
        uint8_t expected[BOOT_BYTES];
        if (session_wire_terminal(expected,peer_first+THREE_RUN_STEPS-1U,peer_manifest,1U,THREE_RUN_STEPS,0U)!=0 ||
            memcmp(expected,g_client_rx,sizeof(expected))!=0 || test_records_status(&g_test_records)!=TEST_COMPLETE) { return -1; }
        memcpy(g_client_tx,g_client_rx,25U); g_client_tx[0]=GW_TERMINAL_ACK;
        if (client_uart_seal(g_client_tx,27U)!=0 || GatewayUart2_Send(g_client_tx,27U)!=0) { return -1; }
        g_peer_service.uart_phase=UART_TERMINAL_TX;
        return 1;
    }
    return 0;
}
#else
static int send_p2(unsigned phase)
{
    size_t length;
    const uint8_t *data=p2_client_read_begin(&client,&length);
    if (data==NULL || PeerSPI2_Send(data,length)!=0) { return -1; }
    g_peer_service.gateway_phase=phase;
    return 1;
}
static int spi_poll(void)
{
    unsigned phase=g_peer_service.gateway_phase;
    if (g_peer_spi2.state==PEER_SPI2_DONE) {
        unsigned received=g_peer_spi2.received;
        if (phase==SPI_COMMAND) {
            const uint8_t *data=PeerSPI2_Data();
#if THREE_BOARD_IP570_STATE3
            if (data[0]==CLIENT_DRIVE_SHARE_TAG) {
                FieldElement shares[SC_DRIVE_WORDS];
#if !LIVE52_RECEIPT
                unsigned i;
#endif
                if (!boot_started || !drive_share_needed || received!=CLIENT_DRIVE_CORRECTION_BYTES ||
                    !runtime_ready_to_start(&runtime) ||
                    client_drive_share_decode(data,runtime.step,boot_epoch,shares)!=0 ||
                    PeerSPI2_Release()!=0) { return -1; }
#if LIVE52_RECEIPT
                if (runtime_set_receipt(&runtime,runtime.step,shares)!=0) { return -1; }
#else
                for (i=0U;i<SC_STATE;++i) {
                    if (field_add(&runtime.state[i],&runtime.state[i],&shares[i])!=FIELD_OK) { return -1; }
                }
#endif
                drive_share_needed=0U;
                schedule_event(g_peer_service.row,PEER_SCHEDULE_STATE);
                if (listen_command()!=0) { return -1; }
                return 1;
            }
            if (drive_share_needed && data[0]==WIRE_P2_COMPACT_PERMIT) { return -1; }
#endif
            if (!boot_started && (data[0]==BOOT_REQUEST || (data[0]>=INIT_P1 && data[0]<=INIT_P2_HI) || g_peer_service.boot_state<BOOT_PREPARED)) {
                if (PeerSPI2_Release()!=0) { return -1; }
                (void)boot_command(data,received);
                if (listen_command()!=0) { return -1; }
                return 1;
            } else {
                uint32_t started_cycle=RuntimeClock_Cycles();
                int status=p2_client_receive(&client,data,received);
                test_records_metric_max(&g_test_records,PEER_METRIC_COMMAND,RuntimeClock_Cycles()-started_cycle, g_peer_service.row+1U);
                if (status<0 || PeerSPI2_Release()!=0) { return -1; }
#if IP570_SCHEDULE_REPLAY
                if (client.material_accepted_step!=UINT64_MAX) {
                    schedule_event((unsigned)(client.material_accepted_step-peer_first),PEER_SCHEDULE_MATERIAL_ACCEPTED);
                }
#endif
                if (status==1) {
#if THREE_BOARD_IP570_DRIVE
                    if (!boot_started && g_peer_service.boot_state!=BOOT_CONTROL_READY) { return -1; }
#endif
                    schedule_event(g_peer_service.row,PEER_SCHEDULE_INPUT);
                    boot_started=1U; g_peer_service.boot_state=BOOT_RUNNING;
                    g_peer_service.input_pending=1U; round_active=1U; round_started=g_board.systick_ms;
                    g_peer_service.gateway_phase=SPI_RESULT_WAIT;
                } else if (client.status_pending) { return send_p2(SPI_STATUS_TX); }
                else if (listen_command()!=0) { return -1; }
                return 1;
            }
        }
        if (phase==SPI_STATUS_TX || phase==SPI_RESULT_TX) {
            int status=p2_client_read_end(&client,received,1);
            if (status<0 || PeerSPI2_Release()!=0) { return -1; }
            if (phase==SPI_RESULT_TX) {
                if (status!=1 || next_round()!=0) { return -1; }
            } else {
                if (status!=0 || listen_command()!=0) { return -1; }
                g_peer_service.gateway_phase=SPI_COMMAND;
            }
            return 1;
        }
        return -1;
    }
    if (phase==SPI_RESULT_WAIT && g_peer_service.phase==WAIT_OUTPUT && client.result_pending) {
        return send_p2(SPI_RESULT_TX);
    }
    return 0;
}
#endif

static void boot_reset(unsigned error)
{
    BootFrame idle={0};
    idle.command=BOOT_STATUS; idle.role=BOARD_ROLE_P1?1U:2U;
    idle.state=BOOT_WAIT;
    boot_encode(boot_reply,1U,&idle,peer_boot_fingerprint);
    Transport_Init(); runtime_abort(&runtime);
#if !BOARD_ROLE_P1
    p2_client_abort(&client);
#if THREE_BOARD_IP570_STATE3
    drive_share_needed=0U;
#endif
#endif
    memset(words,0,sizeof(words)); memset(ahead_prefix,0,sizeof(ahead_prefix)); memset(&stream,0,sizeof(stream));
    InventoryTrace_End();
    memset((void *)&g_peer_service,0,sizeof(g_peer_service));
#if IP570_SCHEDULE_REPLAY
    memset(&g_peer_schedule,0,sizeof(g_peer_schedule));
#endif
    g_peer_service.phase=WAIT_GATEWAY; g_peer_service.boot_error=error;
    g_peer_service.uart_phase=UART_INPUT_RX;
    armed=round_active=boot_started=seed_valid=seed_ahead=ahead_prefix_count=0U;
#if THREE_BOARD_IP570_DRIVE
    initial_seen=0;
#if BOARD_ROLE_P1
    initial_reply_wait=0; initial_nonce=0;
#endif
    memset(initial_parts,0,sizeof(initial_parts));
#endif
#if BOARD_ROLE_P1
    boot_reply_pending=0U;
#endif
    waiting_started=g_board.systick_ms;
    (void)test_records_begin(&g_test_records,BOARD_ROLE_P1?1U:2U,peer_manifest);
}
static int prepare_runtime(void)
{
    FieldElement initial[SC_PREFIX_WORDS];
#if LIVE52_COMPACT
    if (peer_first!=WIRE_FIRST_STEP || THREE_RUN_STEPS!=WIRE_STEP_COUNT) { return 11; }
#endif
    if (load(initial,peer_initial_bytes,SC_PREFIX_WORDS)!=0) { return 11; }
    if (runtime_init(&runtime,BOARD_ROLE_P1?WIRE_P1:WIRE_P2,peer_first,initial,initial+SC_MATRIX_WORDS,
#if BOARD_ROLE_P1
                     &pool,peer_binding)!=0) { return 12; }
#else
                     NULL,NULL)!=0) { return 12; }
    if (p2_client_init_compact(&client,&runtime,peer_binding,peer_measurement_key)!=0) { return 14; }
    if (p2_client_prepare_measurement(&client,peer_first)!=0) { return 15; }
#endif

    return 0;
}
static int boot_command(const uint8_t *data,size_t length)
{
    BootFrame request;
    unsigned error=0U;
#if THREE_BOARD_IP570_DRIVE
    if (length==BOOT_BYTES && data[0]>=INIT_P1 && data[0]<=INIT_P2_HI) {
        uint64_t epoch=0; unsigned i;
        if (boot_started || g_peer_service.boot_state<BOOT_PREPARED || client_uart_check(data,length)!=0) { return -1; }
        for (i=0;i<8U;++i) { epoch=(epoch<<8)|data[1U+i]; }
        if (epoch!=boot_epoch) { return -1; }
#if BOARD_ROLE_P1
        if (data[0]!=INIT_P1) { return -1; }
        {
            uint64_t nonce=0; WireSeedStream masks;
            for (i=0;i<8U;++i) { nonce=(nonce<<8)|data[9U+i]; }
            for (i=17U;i<BOOT_BYTES-2U;++i) { if (data[i]) { return -1; } }
            if (!(nonce>>63) || (initial_seen && nonce!=initial_nonce)) { return -1; }
            if (!initial_seen) {
                if (wire_seed_stream_init_id(&masks,peer_seed_key,nonce,1U)!=0) { return -1; }
                for (i=0;i<SC_STATE;++i) {
                    unsigned attempt; int accepted=0;
                    for (attempt=0;attempt<128U && !accepted;++attempt) {
                        accepted=wire_seed_field(&masks,&runtime.state[i]);
                        if (accepted<0) { return -1; }
                    }
                    if (!accepted) { return -1; }
                }
                memset(&masks,0,sizeof(masks)); initial_nonce=nonce; initial_seen=1U;
                start_seed();
                schedule_event(0U,PEER_SCHEDULE_STATE);
            }
        }
#else
        if (data[0]!=INIT_P2_LO && data[0]!=INIT_P2_HI) { return -1; }
        {
            unsigned part=data[0]-INIT_P2_LO, bit=1U<<part;
#if LIVE52_COMPACT
            for (i=9U+INIT_PART_BYTES;i<BOOT_BYTES-2U;++i) { if (data[i]) { return -1; } }
#endif
            if (initial_seen&bit) {
                if (memcmp(initial_parts+INIT_PART_BYTES*part,data+9U,INIT_PART_BYTES)!=0) { return -1; }
            } else {
                memcpy(initial_parts+INIT_PART_BYTES*part,data+9U,INIT_PART_BYTES); initial_seen|=bit;
                if (initial_seen==3U) {
                    if (load(runtime.state,initial_parts,SC_STATE)!=0) { return -1; }
                    start_seed();
                    schedule_event(0U,PEER_SCHEDULE_STATE);
                }
            }
        }
#endif
        memcpy(boot_reply,data,BOOT_BYTES); boot_reply[0]=(uint8_t)(data[0]+3U);
        if (client_uart_seal(boot_reply,BOOT_BYTES)!=0) { return -1; }
#if BOARD_ROLE_P1
        initial_reply_wait=!IP570_SCHEDULE_B && g_peer_service.boot_state!=BOOT_CONTROL_READY;
        boot_reply_pending=!initial_reply_wait;
#endif
        return 0;
    }
#endif
    if (boot_decode(&request,data,length,0U,BOARD_ROLE_P1?1U:2U,peer_boot_fingerprint)!=0) {
        g_peer_service.boot_error=31U; return -1;
    }
    if (request.command!=BOOT_CONNECT && request.epoch==boot_epoch && request.sequence<boot_last_sequence) { return -1; }
    if (request.command==BOOT_CONNECT) {
        if (request.epoch>boot_epoch || g_peer_service.boot_state==BOOT_WAIT) {
            boot_reset(0U); boot_epoch=request.epoch; boot_last_sequence=0U;
        }
        if (g_peer_service.boot_state==BOOT_WAIT) { g_peer_service.boot_state=BOOT_CONNECTED; }
        request.epoch=boot_epoch; /* Let a rebooted G learn an already live generation. */
    } else if (request.epoch!=boot_epoch || g_peer_service.boot_state==BOOT_WAIT) { error=32U; }
    else if (request.command==BOOT_PEER && g_peer_service.boot_state==BOOT_CONNECTED) {
        g_peer_service.boot_state=BOOT_PEER_WAIT; g_peer_service.phase=HELLO;
#if !BOARD_ROLE_P1
        peer_ended_us=(uint16_t)(PeerBoard_Microseconds()-4U);
#endif
    } else if (request.command==BOOT_PREPARE && g_peer_service.boot_state==BOOT_PEER_OK) {
        g_peer_service.boot_state=BOOT_PREPARING;
        error=(unsigned)prepare_runtime();
        if (!error) {
#if THREE_BOARD_IP570_DRIVE
            /* U/V/W and the matrix prefix do not depend on the PA5 snapshot.
             * Keep the state-dependent prefix gated by INIT_P1 / INIT_P2. */
            init_seed(runtime.step);
            seed_ahead=1U;
            g_peer_service.boot_state=BOOT_PREPARED;
#else
            start_seed();
#endif
        }
        else if (error==15U) { finish(500U); return -1; }
        else { boot_reset(error); }
    }
    if (!error && g_peer_service.boot_state!=BOOT_WAIT) { g_peer_service.boot_error=0U; }
    if (request.sequence>boot_last_sequence) { boot_last_sequence=request.sequence; }
    request.state=g_peer_service.boot_state;
    request.error=error?error:g_peer_service.boot_error;
    boot_encode(boot_reply,1U,&request,peer_boot_fingerprint);
#if BOARD_ROLE_P1
    boot_reply_pending=1U;
#endif
    return 0;
}
void PeerService_Init(void)
{
    BootFrame idle={0};
    boot_reset(0U); boot_epoch=0U; boot_last_sequence=0U;
#if !BOARD_ROLE_P1
    boot_retry_ms=g_board.systick_ms;
#endif
    idle.command=BOOT_STATUS; idle.role=BOARD_ROLE_P1?1U:2U;
    boot_encode(boot_reply,1U,&idle,peer_boot_fingerprint);
#if BOARD_ROLE_P1
    if (GatewayUart2_Init()!=0 || GatewayUart2_Receive(g_client_rx,BOOT_BYTES)!=0) { finish(13U); }
#else
    if (PeerSPI2_Init()!=0) { finish(13U); return; }
    /* NSS may be low while G powers up. Retry arming from the main loop. */
    (void)listen_command();
#endif
}
static int recover_startup(unsigned error)
{
    boot_reset(error);
#if BOARD_ROLE_P1
    if (GatewayUart2_Init()!=0 || GatewayUart2_Receive(g_client_rx,BOOT_BYTES)!=0) { finish(13U); }
#else
    (void)PeerSPI2_Init();
    (void)listen_command();
#endif
    return 0;
}
int PeerService_Poll(void)
{
    int work=0, status;
    uint32_t now=g_board.systick_ms;
    if (g_peer_service.terminal) { PeerExport_Poll(); return 0; }
    Transport_Poll();
    if (g_transport[TRANSPORT_SPI].state==TRANSPORT_FAULT) {
        unsigned error=100U+g_transport[TRANSPORT_SPI].error;
        if (!boot_started) { return recover_startup(error); }
        finish(error); return 0;
    }
#if BOARD_ROLE_P1
    if (g_gateway_uart_error!=GW_UART_OK) {
        if (!boot_started) { return recover_startup(200U+g_gateway_uart_error); }
        finish(200U+g_gateway_uart_error); return 0;
    }
    status=uart_poll();
#else
    if (g_peer_spi2.state==PEER_SPI2_FAULT) {
        if (!boot_started) { return recover_startup(220U+g_peer_spi2.error); }
        finish(220U+g_peer_spi2.error); return 0;
    }
    if (!boot_started && g_peer_spi2.state==PEER_SPI2_IDLE && now-boot_retry_ms>=100U) {
        boot_retry_ms=now; (void)listen_command();
    }
    status=spi_poll();
#endif
    if (status<0) {
        if (!boot_started) { return recover_startup(30U); }
        finish(300U); return 0;
    }
    work|=status;
    if (g_peer_service.terminal) { return 0; }
    /* uart_poll/spi_poll can set round_started or waiting_started after the
       entry snapshot. Refresh to avoid unsigned underflow across SysTick. */
    now=g_board.systick_ms;
    if ((round_active && now-round_started>=500U) ||
        (boot_started && !round_active && now-waiting_started>=30000U)) { finish(400U); return 0; }
    if (g_peer_service.phase==SEED) {
#if IP570_SCHEDULE_REPLAY
        work|=seed_index<(BOARD_ROLE_P1?SC_P1_WORDS:SC_UV_WORDS);
#else
        work=1;
#endif
        if (seed_poll()!=0) { finish(500U); return 0; }
        work|=g_peer_service.phase!=SEED;
    }
    if (g_peer_service.phase==WAIT_INPUT && g_peer_service.input_pending) {
#if BOARD_ROLE_P1
        status=runtime_input(&runtime,pending_input,sizeof(pending_input),g_spi_tx,WIRE_MAX_TX_BYTES,&application_length);
#else
        status=p2_client_apply_input(&client,g_spi_tx,WIRE_MAX_TX_BYTES,&application_length);
#endif
        if (status!=0) { finish(501U); return 0; }
        g_peer_service.input_pending=0U; g_peer_service.phase=SUFFIX1; work=1;
    }
    if (g_peer_service.phase!=SEED && g_peer_service.phase!=WAIT_INPUT &&
        g_peer_service.phase!=WAIT_OUTPUT && g_peer_service.phase!=FINISHED && g_peer_service.phase!=WAIT_GATEWAY) {
        if (!armed) {
#if !BOARD_ROLE_P1
            if ((uint16_t)(PeerBoard_Microseconds()-peer_ended_us)<4U) { return 1; }
#endif
            if (begin_frame()!=0) {
                if (!boot_started) { return recover_startup(60U+g_peer_service.phase); }
                finish(600U+g_peer_service.phase); return 0;
            }
            armed=1U; work=1;
        }
        if (g_transport[TRANSPORT_SPI].state==TRANSPORT_DONE) {
            armed=0U;
            if (end_frame()!=0) {
                if (!boot_started) { return recover_startup(70U+g_peer_service.phase); }
                finish(700U+g_peer_service.phase); return 0;
            }
            work=1;
        }
    }
    /* Next-step candidates may expand a full ChaCha block. Keep them out of
     * the suffix/truncation/READY sequence, including SPI arm and teardown. */
    if (seed_ahead && (g_peer_service.phase==WAIT_GATEWAY || g_peer_service.phase==WAIT_INPUT ||
                       g_peer_service.phase==WAIT_OUTPUT) &&
        seed_index<(BOARD_ROLE_P1?SC_P1_WORDS:SC_UV_WORDS)) {
        if (seed_candidate()<0) { finish(500U); return 0; }
        work=1;
    }
    if (g_transport[TRANSPORT_SPI].state==TRANSPORT_ACTIVE) { work=1; }
    return work;
}

#endif
