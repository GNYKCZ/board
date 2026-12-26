/* HAL shims mapping unmodified Live52 semi-honest G, P1, P2 firmware to wireless ESP-NOW lanes.
 * Strict single-owner contract: called only by ctrlTask on Core 1. */
#include "fc_link.h"
#include "stm32f10x.h"
#include <string.h>
#include <stdio.h>
#include "esp_attr.h"

#if FC_ROLE == 0
#include "gateway.h"
#include "hardware_links.h"
#include "usart2_p1.h"
#include "spi2_p2.h"
#include "timebase.h"
#include "usart1_debug.h"
#include "records.h"
#include "session_wire.h"
#include "motor_test.h"
#include "spi1_m.h"

volatile uint32_t g_gateway_ms;
volatile uint32_t g_run_event_epoch, g_run_irq_cycle, g_run_irq_pending;
volatile uint32_t g_run_wall_us, g_run_wall_tick;

FcBkp fc_bkp;
static uint32_t s_boot_epoch;
int GatewayBoard_Init(void) {
    if (!s_boot_epoch) s_boot_epoch = fc_boot_epoch();
    fc_bkp.DR2 = (uint16_t)s_boot_epoch; fc_bkp.DR3 = (uint16_t)(s_boot_epoch >> 16);
    GatewayLinks_SetBootEpoch(s_boot_epoch);
    return 0;
}
uint16_t Timebase_Microseconds(void) { return (uint16_t)fc_now_us(); }
int USART1Debug_Init(void) { return 0; }
void USART1Debug_Poll(void) {}

/* --- G <-> P1 (replaces USART2) over FC_LANE_GP1 --- */
volatile enum GatewayUartState g_gateway_uart_rx, g_gateway_uart_tx;
volatile enum GatewayUartError g_gateway_uart_error;
volatile uint32_t g_gateway_uart_fault[4];

static uint8_t *s_u_rx;
static uint16_t s_u_rx_len;

static void IRAM_ATTR gp1_poll(void) {
    if (g_gateway_uart_rx == GW_UART_ACTIVE && s_u_rx) {
        uint8_t tmp[FC_MSG_MAX];
        unsigned got = 0;
        int rc = fc_radio_recv(FC_LANE_GP1, tmp, sizeof(tmp), &got);
        if (rc < 0) { g_gateway_uart_error = GW_UART_LINE; return; }
        if (rc == 1) {
            if (got != s_u_rx_len) { g_gateway_uart_error = GW_UART_SHORT; g_gateway_uart_fault[2] = got; return; }
            memcpy(s_u_rx, tmp, got);
            s_u_rx = NULL;
            g_gateway_uart_rx = GW_UART_DONE;
        }
    }
}

int GatewayUart2_Init(void) {
    g_gateway_uart_rx = GW_UART_IDLE;
    g_gateway_uart_tx = GW_UART_IDLE;
    g_gateway_uart_error = GW_UART_OK;
    s_u_rx = NULL;
    s_u_rx_len = 0;
    return 0;
}
int GatewayUart2_Receive(uint8_t *data, uint16_t length) {
    if (!data || !length || length > FC_MSG_MAX) return -1;
    s_u_rx = data;
    s_u_rx_len = length;
    g_gateway_uart_rx = GW_UART_ACTIVE;
    gp1_poll();
    return 0;
}
int GatewayUart2_Send(const uint8_t *data, uint16_t length) {
    if (!data || !length || length > FC_MSG_MAX) return -1;
    int rc = fc_radio_send(FC_LANE_GP1, data, length, 1);
    if (rc < 0) { g_gateway_uart_error = GW_UART_LINE; return -1; }
    if (rc == 0) {
        /* Queue briefly full; keep active so caller waits? Never stall hard. */
        g_gateway_uart_error = GW_UART_DMA;
        return -1;
    }
    g_gateway_uart_tx = GW_UART_DONE;
    return 0;
}
void GatewayUart2_Stop(void) {
    s_u_rx = NULL; s_u_rx_len = 0;
    if (s_boot_epoch) fc_radio_flush(FC_LANE_GP1);
    g_gateway_uart_rx = GW_UART_IDLE;
    g_gateway_uart_tx = GW_UART_IDLE;
}
void GatewayUart2_RxIRQ(void) {}
void GatewayUart2_TxIRQ(void) {}
void GatewayUart2_USARTIRQ(void) {}

/* --- G <-> P2 (replaces SPI2) over FC_LANE_GP2_BOOT & FC_LANE_GP2_DATA --- */
volatile Spi2Diagnostics g_spi2_p2;
static uint8_t *s_p2_rx;
static unsigned s_p2_lane;
static uint16_t s_p2_len;
static uint8_t  s_p2_pending_tx[FC_MSG_MAX];
static uint16_t s_p2_pending_tx_len;
static unsigned s_p2_pending_urgent;
static unsigned s_p2_has_pending_tx;

int SPI2P2_Init(void) {
    memset((void *)&g_spi2_p2, 0, sizeof(g_spi2_p2));
    s_p2_rx = NULL; s_p2_len = 0; s_p2_has_pending_tx = 0;
    g_spi2_p2.state = SPI2_IDLE;
    g_spi2_p2.synchronized = 1U;
    return 0;
}
int SPI2P2_Start(const uint8_t *tx, uint8_t *rx, uint16_t length, uint32_t now, uint32_t budget) {
    if (!tx || !rx || !length || length > FC_MSG_MAX) { g_spi2_p2.error = SPI2_LENGTH_ERROR; g_spi2_p2.state = SPI2_FAULT; return -1; }
    g_spi2_p2.started = now;
    g_spi2_p2.budget = budget;
    g_spi2_p2.length = length;
    g_spi2_p2.transferred = 0;
    g_spi2_p2.error = SPI2_OK;
    s_p2_rx = rx;
    s_p2_len = length;

    /* Under LIVE52_COMPACT + LIVE52_RECEIPT, GW_IO_MATERIAL (0x30..0x33) is ALSO 69 B == BOOT_BYTES!
     * Always distinguish boot/init/terminal frames by message tag tx[0], never by length alone. */
    if (length == BOOT_BYTES &&
        (tx[0] == BOOT_REQUEST || tx[0] == INIT_P2_LO || tx[0] == INIT_P2_HI || tx[0] == GW_TERMINAL)) {
        int rc = fc_radio_send(FC_LANE_GP2_BOOT, tx, length, 1);
        if (rc <= 0) { g_spi2_p2.error = SPI2_BUS_ERROR; g_spi2_p2.state = SPI2_FAULT; return -1; }
        s_p2_lane = FC_LANE_GP2_BOOT;
        g_spi2_p2.state = SPI2_ACTIVE;
        g_spi2_p2.needs_poll = 1U;
        return 0;
    }

    /* hardware_links.c already acquired the request, so Gateway_NextRequest() returns NULL here.
     * issue() zero-fills tx for reads (tx[0]==0); every write begins with a non-zero wire tag. */
    if (tx[0] != 0U) {
        unsigned urgent = (tx[0] == WIRE_P2_COMPACT_PERMIT) ? 1U : 0U;
        int rc = fc_radio_send(FC_LANE_GP2_DATA, tx, length, urgent);
        if (rc < 0) { g_spi2_p2.error = SPI2_BUS_ERROR; g_spi2_p2.state = SPI2_FAULT; return -1; }
        if (rc == 0) {
            memcpy(s_p2_pending_tx, tx, length);
            s_p2_pending_tx_len = length;
            s_p2_pending_urgent = urgent;
            s_p2_has_pending_tx = 1U;
            g_spi2_p2.state = SPI2_ACTIVE;
            g_spi2_p2.needs_poll = 1U;
            return 0;
        }
        g_spi2_p2.transferred = length;
        g_spi2_p2.state = SPI2_DONE;
        g_spi2_p2.needs_poll = 1U;
        return 0;
    }
    /* Read from P2: GW_IO_RESULT or GW_IO_CREDIT. */
    s_p2_lane = FC_LANE_GP2_DATA;
    g_spi2_p2.state = SPI2_ACTIVE;
    g_spi2_p2.needs_poll = 1U;
    SPI2P2_Poll(now);
    return 0;
}
void SPI2P2_Poll(uint32_t now) {
    gp1_poll();
    if (g_spi2_p2.state != SPI2_ACTIVE) return;
    if (s_p2_has_pending_tx) {
        int rc = fc_radio_send(FC_LANE_GP2_DATA, s_p2_pending_tx, s_p2_pending_tx_len, s_p2_pending_urgent);
        if (rc < 0) { g_spi2_p2.error = SPI2_BUS_ERROR; g_spi2_p2.state = SPI2_FAULT; s_p2_has_pending_tx = 0; return; }
        if (rc == 1) {
            s_p2_has_pending_tx = 0;
            g_spi2_p2.transferred = s_p2_pending_tx_len;
            g_spi2_p2.state = SPI2_DONE;
        }
        return;
    }
    uint8_t tmp[FC_MSG_MAX];
    unsigned got = 0;
    int rc = fc_radio_recv(s_p2_lane, tmp, sizeof(tmp), &got);
    if (rc < 0) { g_spi2_p2.error = SPI2_BUS_ERROR; g_spi2_p2.state = SPI2_FAULT; return; }
    if (rc == 1) {
        if (got != s_p2_len) { g_spi2_p2.error = SPI2_LENGTH_ERROR; g_spi2_p2.state = SPI2_FAULT; return; }
        memcpy(s_p2_rx, tmp, got);
        g_spi2_p2.transferred = (uint16_t)got;
        g_spi2_p2.state = SPI2_DONE;
        return;
    }
    if (now - g_spi2_p2.started >= g_spi2_p2.budget) {
        g_spi2_p2.error = SPI2_TIMEOUT;
        g_spi2_p2.state = SPI2_FAULT;
    }
}
void SPI2P2_Stop(void) {
    s_p2_rx = NULL; s_p2_len = 0; s_p2_has_pending_tx = 0;
    fc_radio_flush(FC_LANE_GP2_BOOT);
    g_spi2_p2.state = SPI2_IDLE;
    g_spi2_p2.needs_poll = 0;
}
void SPI2P2_RxIRQ(void) {}
void SPI2P2_TxIRQ(void) {}
void SPI2P2_ErrorIRQ(void) {}
void SPI2P2_ReadyIRQ(void) {}

/* Control wrappers called by app_main.cpp */
void fc_control_init(uint32_t epoch) {
    s_boot_epoch = epoch ? epoch : 1U;
    fc_bkp.DR2 = (uint16_t)s_boot_epoch; fc_bkp.DR3 = (uint16_t)(s_boot_epoch >> 16);
    g_gateway_ms = fc_now_ms();
    Gateway_Init();
}
int fc_control_step(void) {
    g_gateway_ms = fc_now_ms();
    if (!fc_radio_online()) return 0;
    gp1_poll();
    SPI2P2_Poll(g_gateway_ms);
    int w = Gateway_Poll();
    gp1_poll();
    return w;
}
void fc_control_stop(void) {
    Gateway_StopSession();
}
void fc_control_status(char *buf, size_t cap) {
    GatewayBootIssue bi = GatewayLinks_BootIssue();
    GatewayBootIssue br = GatewayLinks_BootRetry();
    uint16_t it[5] = {0}, ia[4] = {0}; uint32_t ist = 0;
    GatewayLinks_InitialTiming(it, ia, &ist);
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
    extern volatile uint32_t g_wl_misses;
    unsigned wl_m = (unsigned)g_wl_misses;
#else
    unsigned wl_m = 0U;
#endif
    snprintf(buf, cap,
             "gw_st=%u bst=%u rst=%u rs=%s berr=%u gerr=%u m_ph=%u m_rdy=%u m_cnt=%u cmd_max=%u prep_max=%u gap_min=%u rty=%u wl_miss=%u ref_n=%u ref_avg=%u ref_emp=%u",
             (unsigned)Gateway_State(), (unsigned)GatewayLinks_BootStage(),
             (unsigned)g_motor_test.restarts, g_motor_startup_retry ? g_motor_startup_retry : "-",
             (unsigned)g_gateway_business_records.first_error, (unsigned)g_gateway_records.first_error,
             (unsigned)g_motor_test.phase, (unsigned)g_motor_test.ready, (unsigned)g_motor_test.completed,
             (unsigned)g_motor_budget.max_command_us, (unsigned)g_motor_budget.max_prepare_us,
             (unsigned)(g_motor_budget.gaps ? g_motor_budget.min_gap_us : 0U),
             (unsigned)g_motor_budget.retry_count, wl_m,
#if GW_LIVE_REFILL_TRACE
             (unsigned)g_gateway_refill_timing.count,
             (unsigned)(g_gateway_refill_timing.count ? (g_gateway_refill_timing.sum_us / g_gateway_refill_timing.count) : 0U),
             (unsigned)g_gateway_refill_timing.empty_before_next
#else
             0U, 0U, 0U
#endif
             );
    (void)bi; (void)br; (void)ist;
}
void fc_motor_diag(char *buf, size_t cap) {
    snprintf(buf, cap,
             "m_st=%u m_flt=%u m_adc=0x%X prev=%u pos_q16=%ld ang_q16=%ld init_ms=%u",
             (unsigned)g_motor_test.m_state, (unsigned)g_motor_test.m_fault,
             (unsigned)g_motor_test.m_adc_detail, (unsigned)g_motor_test.previews,
             (long)g_motor_test.preview_position, (long)g_motor_test.preview_angle,
             (unsigned)g_motor_test.initial_sync_ms);
}

#else /* FC_ROLE == 1 (P1) or FC_ROLE == 2 (P2) */
#include "board.h"
#include "board_transport.h"
#include "peer_board.h"
#include "peer_export.h"
#include "peer_service.h"
#include "peer_spi2.h"
#include "session_wire.h"
#include "usart2_p1.h"
#include "field.h"
#include "wire.h"
#include <stdio.h>

volatile BoardDiagnostics g_board;
volatile TransportLane g_transport[TRANSPORT_LANES];
volatile uint32_t g_run_event_epoch, g_run_irq_cycle, g_run_irq_pending;
volatile uint32_t g_run_wall_us, g_run_wall_tick;
uint8_t g_spi_rx[BOARD_SPI_BUFFER_SIZE], g_spi_tx[BOARD_SPI_BUFFER_SIZE];
#ifdef BOARD_CLIENT_RX_BUFFER_SIZE
uint8_t g_client_rx[BOARD_CLIENT_RX_BUFFER_SIZE];
#else
uint8_t g_client_rx[BOARD_DMA_BUFFER_SIZE];
#endif
uint8_t g_client_tx[BOARD_DMA_BUFFER_SIZE];

uint16_t PeerBoard_Microseconds(void) { return (uint16_t)fc_now_us(); }
void PeerExport_Init(void) {}
void PeerExport_Poll(void) {}

/* --- P1<->P2 full-duplex wireless swap over FC_LANE_P1P2 --- */
static int s_p2p_active;
static uint8_t s_p2p_tx_buf[BOARD_SPI_BUFFER_SIZE];
static unsigned s_p2p_tx_pending;
static unsigned s_p2p_tx_only;
#if FC_ROLE == 1
static uint8_t s_p1_ready1_buf[8];
static uint16_t s_p1_ready1_len;
#elif FC_ROLE == 2 && defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
static uint8_t s_p2_trunc_hdr[WIRE_HEADER_BYTES];
static uint8_t s_p2_trunc_hdr_valid;
#endif

static void p2p_finish_tx_only(uint16_t length) {
    if (length >= 2U) {
        size_t pay = (size_t)length - 2U;
        uint16_t crc;
        memset(g_spi_rx, 0, pay);
        crc = wire_crc16_ccitt_false(g_spi_rx, pay);
        g_spi_rx[pay] = (uint8_t)(crc >> 8);
        g_spi_rx[pay + 1U] = (uint8_t)crc;
    }
    g_transport[TRANSPORT_SPI].transferred = length;
    g_transport[TRANSPORT_SPI].state = TRANSPORT_DONE;
    s_p2p_tx_only = 0U;
}

void Transport_Init(void) {
    memset((void *)g_transport, 0, sizeof(g_transport));
    s_p2p_active = 0; s_p2p_tx_pending = 0; s_p2p_tx_only = 0;
#if FC_ROLE == 1
    s_p1_ready1_len = 0;
#elif FC_ROLE == 2 && defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
    s_p2_trunc_hdr_valid = 0;
#endif
    fc_radio_flush(FC_LANE_P1P2);
}
int Transport_SPI_Arm(uint16_t length, uint32_t timeout_ms) {
    if (!length || length > BOARD_SPI_BUFFER_SIZE || length > FC_MSG_MAX) return -1;
    if (s_p2p_active) return -1;
    g_transport[TRANSPORT_SPI].expected = length;
    g_transport[TRANSPORT_SPI].started_ms = fc_now_ms();
    g_transport[TRANSPORT_SPI].timeout_ms = timeout_ms;
    g_transport[TRANSPORT_SPI].error = 0;
    g_transport[TRANSPORT_SPI].transferred = 0;
    g_transport[TRANSPORT_SPI].state = TRANSPORT_ACTIVE;
    s_p2p_active = 1;
    /* One-way P1<->P2 protocol phases (TRUNCATE, READY1, READY2) only carried zero dummy bytes
     * on STM32 full-duplex SPI. Over ordered reliable ESP-NOW, skip transmitting zero dummies and
     * complete the sender immediately once queued (keeping full-duplex swap for HELLO/PREFIX/SUFFIX). */
    s_p2p_tx_only = (g_spi_tx[0] == WIRE_TRUNCATION || g_spi_tx[0] == WIRE_READY) ? 1U : 0U;
#if FC_ROLE == 2
    /* P2 READY2 (5 B, 0-payload echo) is elided on air; G gates commit on BOTH P1 OUTPUT and P2 RESULT. */
    if (g_spi_tx[0] == WIRE_READY && length <= 8U) {
        s_p2p_tx_pending = 0U;
        p2p_finish_tx_only(length);
        return 0;
    }
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
    /* Save step header from P2 TRUNCATION so P2 can locally synthesize P1's 0-payload READY1. */
    if (g_spi_tx[0] == WIRE_TRUNCATION && length >= WIRE_HEADER_BYTES + 2U) {
        memcpy(s_p2_trunc_hdr, g_spi_tx, WIRE_HEADER_BYTES);
        s_p2_trunc_hdr_valid = 1U;
    }
#endif
#endif
    if (g_spi_tx[0] == 0U) {
        s_p2p_tx_pending = 0U;
#if FC_ROLE == 1
        /* Synthesize P2's 0-payload READY2 header locally after P1 has emitted READY1. */
        if (s_p1_ready1_len == length && length <= 8U) {
            memcpy(g_spi_rx, s_p1_ready1_buf, length);
            s_p1_ready1_len = 0U;
            g_transport[TRANSPORT_SPI].transferred = length;
            g_transport[TRANSPORT_SPI].state = TRANSPORT_DONE;
            return 0;
        }
#elif FC_ROLE == 2 && defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
        /* Wireless 4-hop mode: elide P1->P2 0x05 READY1 (0 payload). P2 already verified P1's
         * 0x03 SUFFIX1 for this step and emitted 0x04 TRUNCATION; G still gates commit on BOTH
         * P1 OUTPUT (0x06) and P2 RESULT (0x38). */
        if (s_p2_trunc_hdr_valid && length == WIRE_HEADER_BYTES + 2U) {
            uint16_t crc;
            g_spi_rx[0] = WIRE_READY;
            memcpy(g_spi_rx + 1U, s_p2_trunc_hdr + 1U, WIRE_HEADER_BYTES - 1U);
            crc = wire_crc16_ccitt_false(g_spi_rx, WIRE_HEADER_BYTES);
            g_spi_rx[WIRE_HEADER_BYTES] = (uint8_t)(crc >> 8);
            g_spi_rx[WIRE_HEADER_BYTES + 1U] = (uint8_t)crc;
            s_p2_trunc_hdr_valid = 0U;
            g_transport[TRANSPORT_SPI].transferred = length;
            g_transport[TRANSPORT_SPI].state = TRANSPORT_DONE;
            return 0;
        }
#endif
        Transport_Poll();
        return 0;
    }
#if FC_ROLE == 1
    if (g_spi_tx[0] == WIRE_READY && length <= 8U) {
        memcpy(s_p1_ready1_buf, g_spi_tx, length);
        s_p1_ready1_len = length;
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
        /* Wireless 4-hop mode: P1 READY1 (0x05) is elided on air; advance directly to READY2 -> 0x06. */
        s_p2p_tx_pending = 0U;
        p2p_finish_tx_only(length);
        return 0;
#endif
    }
#endif
    int rc = fc_radio_send(FC_LANE_P1P2, g_spi_tx, length, length < 200U ? 1U : 0U);
    if (rc < 0) {
        g_transport[TRANSPORT_SPI].error = TRANSPORT_ERROR_BUS;
        g_transport[TRANSPORT_SPI].state = TRANSPORT_FAULT;
        s_p2p_tx_only = 0U;
        return -1;
    }
    if (rc == 0) {
        memcpy(s_p2p_tx_buf, g_spi_tx, length);
        s_p2p_tx_pending = 1U;
    } else if (s_p2p_tx_only) {
        p2p_finish_tx_only(length);
        return 0;
    }
    Transport_Poll();
    return 0;
}
int Transport_ClientReceive(uint16_t l, uint32_t t) { (void)l; (void)t; return -1; }
int Transport_ClientSend(uint16_t l, uint32_t t)    { (void)l; (void)t; return -1; }
int Transport_Release(unsigned lane) {
    if (lane >= TRANSPORT_LANES) return -1;
    g_transport[lane].state = TRANSPORT_IDLE;
    g_transport[lane].transferred = 0;
    if (lane == TRANSPORT_SPI) { s_p2p_active = 0; s_p2p_tx_pending = 0; s_p2p_tx_only = 0; }
    return 0;
}
void IRAM_ATTR Transport_Poll(void) {
    if (!s_p2p_active || g_transport[TRANSPORT_SPI].state != TRANSPORT_ACTIVE) return;
    if (s_p2p_tx_pending) {
        unsigned exp_len = g_transport[TRANSPORT_SPI].expected;
        int rc = fc_radio_send(FC_LANE_P1P2, s_p2p_tx_buf, exp_len, exp_len < 200U ? 1U : 0U);
        if (rc < 0) {
            g_transport[TRANSPORT_SPI].error = TRANSPORT_ERROR_BUS;
            g_transport[TRANSPORT_SPI].state = TRANSPORT_FAULT;
            s_p2p_tx_only = 0U;
            return;
        }
        if (rc == 1) {
            s_p2p_tx_pending = 0;
            if (s_p2p_tx_only) { p2p_finish_tx_only((uint16_t)exp_len); return; }
        } else if (s_p2p_tx_only) {
            if (fc_now_ms() - g_transport[TRANSPORT_SPI].started_ms >= g_transport[TRANSPORT_SPI].timeout_ms) {
                g_transport[TRANSPORT_SPI].error = TRANSPORT_ERROR_TIMEOUT;
                g_transport[TRANSPORT_SPI].state = TRANSPORT_FAULT;
                s_p2p_tx_only = 0U;
            }
            return;
        }
    }
    uint8_t tmp[FC_MSG_MAX];
    unsigned got = 0;
    int rc = fc_radio_recv(FC_LANE_P1P2, tmp, sizeof(tmp), &got);
    if (rc < 0) {
        g_transport[TRANSPORT_SPI].error = TRANSPORT_ERROR_BUS;
        g_transport[TRANSPORT_SPI].state = TRANSPORT_FAULT;
        return;
    }
    if (rc == 1) {
        if (got != g_transport[TRANSPORT_SPI].expected) {
            g_transport[TRANSPORT_SPI].error = TRANSPORT_ERROR_LENGTH;
            g_transport[TRANSPORT_SPI].state = TRANSPORT_FAULT;
            return;
        }
        memcpy(g_spi_rx, tmp, got);
        g_transport[TRANSPORT_SPI].transferred = got;
        g_transport[TRANSPORT_SPI].state = TRANSPORT_DONE;
        return;
    }
    if (fc_now_ms() - g_transport[TRANSPORT_SPI].started_ms >= g_transport[TRANSPORT_SPI].timeout_ms) {
        g_transport[TRANSPORT_SPI].error = TRANSPORT_ERROR_TIMEOUT;
        g_transport[TRANSPORT_SPI].state = TRANSPORT_FAULT;
    }
}
void Transport_Stop(void) {
    s_p2p_active = 0; s_p2p_tx_pending = 0; s_p2p_tx_only = 0;
#if FC_ROLE == 1
    s_p1_ready1_len = 0;
#elif FC_ROLE == 2 && defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
    s_p2_trunc_hdr_valid = 0;
#endif
    g_transport[TRANSPORT_SPI].state = TRANSPORT_IDLE;
}
int Transport_Quiescent(void) { return !s_p2p_active; }

/* --- P1 <-> G (replaces USART2) over FC_LANE_GP1 --- */
volatile enum GatewayUartState g_gateway_uart_rx, g_gateway_uart_tx;
volatile enum GatewayUartError g_gateway_uart_error;
volatile uint32_t g_gateway_uart_fault[4];
static uint8_t *s_p1_rx;
static uint16_t s_p1_rx_len;

static void IRAM_ATTR p1_gp1_poll(void) {
#if FC_ROLE == 1
    if (g_gateway_uart_rx == GW_UART_ACTIVE && s_p1_rx) {
        uint8_t tmp[FC_MSG_MAX];
        unsigned got = 0;
        int rc = fc_radio_recv(FC_LANE_GP1, tmp, sizeof(tmp), &got);
        if (rc < 0) { g_gateway_uart_error = GW_UART_LINE; return; }
        if (rc == 1) {
            if (got != s_p1_rx_len) { g_gateway_uart_error = GW_UART_SHORT; g_gateway_uart_fault[2] = got; return; }
            memcpy(s_p1_rx, tmp, got);
            s_p1_rx = NULL;
            g_gateway_uart_rx = GW_UART_DONE;
        }
    }
#endif
}
int GatewayUart2_Init(void) {
    g_gateway_uart_rx = GW_UART_IDLE; g_gateway_uart_tx = GW_UART_IDLE;
    g_gateway_uart_error = GW_UART_OK; s_p1_rx = NULL; s_p1_rx_len = 0;
    return 0;
}
int GatewayUart2_Receive(uint8_t *data, uint16_t length) {
#if FC_ROLE == 1
    if (!data || !length || length > FC_MSG_MAX) return -1;
    s_p1_rx = data; s_p1_rx_len = length;
    g_gateway_uart_rx = GW_UART_ACTIVE;
    p1_gp1_poll();
    return 0;
#else
    (void)data; (void)length; return 0;
#endif
}
int GatewayUart2_Send(const uint8_t *data, uint16_t length) {
#if FC_ROLE == 1
    if (!data || !length || length > FC_MSG_MAX) return -1;
    int rc = fc_radio_send(FC_LANE_GP1, data, length, 1);
    if (rc <= 0) { g_gateway_uart_error = GW_UART_LINE; return -1; }
    g_gateway_uart_tx = GW_UART_DONE;
    return 0;
#else
    (void)data; (void)length; return 0;
#endif
}
void GatewayUart2_Stop(void) {
    s_p1_rx = NULL; s_p1_rx_len = 0;
    g_gateway_uart_rx = GW_UART_IDLE; g_gateway_uart_tx = GW_UART_IDLE;
}

/* --- P2 <-> G (replaces PeerSPI2) over FC_LANE_GP2_BOOT & FC_LANE_GP2_DATA --- */
volatile PeerSpi2Diagnostics g_peer_spi2;
static uint8_t s_p2_rx_buf[FC_MSG_MAX];
static unsigned s_p2_boot_reply_pending;

static void p2_gp2_poll(void) {
#if FC_ROLE == 2
    if (g_peer_spi2.state != PEER_SPI2_ARMED || g_peer_spi2.transmitting) return;
    uint8_t tmp[FC_MSG_MAX];
    unsigned got = 0;
    int rc = fc_radio_recv(FC_LANE_GP2_BOOT, tmp, sizeof(tmp), &got);
    if (rc < 0) { g_peer_spi2.error = PEER_SPI2_BUS; g_peer_spi2.state = PEER_SPI2_FAULT; return; }
    if (rc == 1) {
        if (got != BOOT_BYTES) { g_peer_spi2.error = PEER_SPI2_LENGTH; g_peer_spi2.state = PEER_SPI2_FAULT; return; }
        memcpy(s_p2_rx_buf, tmp, got);
        g_peer_spi2.received = got;
        g_peer_spi2.state = PEER_SPI2_DONE;
        s_p2_boot_reply_pending = 1U;
        return;
    }
    rc = fc_radio_recv(FC_LANE_GP2_DATA, tmp, sizeof(tmp), &got);
    if (rc < 0) { g_peer_spi2.error = PEER_SPI2_BUS; g_peer_spi2.state = PEER_SPI2_FAULT; return; }
    if (rc == 1) {
        memcpy(s_p2_rx_buf, tmp, got);
        g_peer_spi2.received = got;
        g_peer_spi2.state = PEER_SPI2_DONE;
    }
#endif
}
int PeerSPI2_Init(void) {
    memset((void *)&g_peer_spi2, 0, sizeof(g_peer_spi2));
    s_p2_boot_reply_pending = 0;
    g_peer_spi2.state = PEER_SPI2_IDLE;
#if FC_ROLE == 2
    fc_radio_flush(FC_LANE_GP2_DATA);
#endif
    return 0;
}
int PeerSPI2_Receive(void) {
    g_peer_spi2.transmitting = 0;
    g_peer_spi2.state = PEER_SPI2_ARMED;
    p2_gp2_poll();
    return 0;
}
int PeerSPI2_Listen(const uint8_t reply[BOOT_BYTES]) {
#if FC_ROLE == 2
    if (s_p2_boot_reply_pending && reply) {
        /* PeerService just processed the boot command and updated boot_reply. Reply now! */
        s_p2_boot_reply_pending = 0;
        (void)fc_radio_send(FC_LANE_GP2_BOOT, reply, BOOT_BYTES, 1);
    }
    g_peer_spi2.transmitting = 0;
    g_peer_spi2.state = PEER_SPI2_ARMED;
    p2_gp2_poll();
    return 0;
#else
    (void)reply; return 0;
#endif
}
int PeerSPI2_Send(const uint8_t *bytes, size_t length) {
#if FC_ROLE == 2
    if (!bytes || !length || length > FC_MSG_MAX) return -1;
    unsigned urgent = (length == WIRE_P2_COMPACT_RESULT_BYTES) ? 1U : 0U;
    int rc = fc_radio_send(FC_LANE_GP2_DATA, bytes, (unsigned)length, urgent);
    if (rc <= 0) { g_peer_spi2.error = PEER_SPI2_BUS; g_peer_spi2.state = PEER_SPI2_FAULT; return -1; }
    g_peer_spi2.transmitting = 1;
    g_peer_spi2.received = (unsigned)length;
    g_peer_spi2.state = PEER_SPI2_DONE;
    return 0;
#else
    (void)bytes; (void)length; return 0;
#endif
}
const uint8_t *PeerSPI2_Data(void) { return s_p2_rx_buf; }
int PeerSPI2_Release(void) {
    g_peer_spi2.state = PEER_SPI2_IDLE;
    g_peer_spi2.transmitting = 0;
    g_peer_spi2.received = 0;
    return 0;
}
void PeerSPI2_Stop(void) {
    s_p2_boot_reply_pending = 0;
    g_peer_spi2.state = PEER_SPI2_IDLE;
}

void fc_control_init(uint32_t epoch) {
    (void)epoch;
    memset((void *)&g_board, 0, sizeof(g_board));
    g_board.systick_ms = fc_now_ms();
    g_board.field_self_test_errors = field_self_test();
    g_board.wire_self_test_errors = wire_self_test();
    if (g_board.field_self_test_errors) g_board.errors |= BOARD_ERROR_FIELD;
    if (g_board.wire_self_test_errors)  g_board.errors |= BOARD_ERROR_WIRE;
    if (g_board.errors) { fc_radio_fail(71); return; }
    g_board.initialized = 1;
    Transport_Init();
    PeerService_Init();
}
int fc_control_step(void) {
    g_board.systick_ms = fc_now_ms();
    if (!fc_radio_online() || !g_board.initialized) return 0;
    uint32_t p0 = g_peer_service.phase, r0 = g_peer_service.row;
    uint32_t f0 = g_peer_service.frames, b0 = g_peer_service.boot_state;
    uint32_t t0 = g_transport[TRANSPORT_SPI].state;
    p1_gp1_poll();
    p2_gp2_poll();
    Transport_Poll();
    int w = PeerService_Poll();
    p1_gp1_poll();
    p2_gp2_poll();
    /* PeerService_Poll sets work=1 whenever TRANSPORT_SPI is ACTIVE (STM32 DMA polling).
     * On ESP32-S3 deliverLane() wakes fc-ctrl immediately on RX; sleep when idle in ACTIVE
     * to avoid Core-1 spinlock contention with radioTask and IDLE1 task_wdt triggers. */
    if (w && t0 == TRANSPORT_ACTIVE && g_transport[TRANSPORT_SPI].state == TRANSPORT_ACTIVE &&
        !s_p2p_tx_pending && g_peer_service.phase == p0 && g_peer_service.row == r0 &&
        g_peer_service.frames == f0 && g_peer_service.boot_state == b0) {
        return 0;
    }
    return w;
}
void fc_control_stop(void) {
    Transport_Stop();
    GatewayUart2_Stop();
    PeerSPI2_Stop();
}
void fc_control_status(char *buf, size_t cap) {
    snprintf(buf, cap, "ps_ph=%u boot=%u berr=%u row=%u fail=%u term=%u fr=%u",
             (unsigned)g_peer_service.phase, (unsigned)g_peer_service.boot_state,
             (unsigned)g_peer_service.boot_error, (unsigned)g_peer_service.row, (unsigned)g_peer_service.failure,
             (unsigned)g_peer_service.terminal, (unsigned)g_peer_service.frames);
}
#endif
