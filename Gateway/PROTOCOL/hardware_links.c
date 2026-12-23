#include "hardware_links.h"
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
#include "gateway.h"
#include <string.h>

static uint64_t r3_boot_epoch;

int GatewayLinks_Configure(const uint8_t binding[32], uint64_t first,
                           const uint8_t fingerprints[2][32])
{
    (void)binding; (void)first; (void)fingerprints;
    return 0;
}

const GatewayLinkDriver *GatewayLinks_Driver(void) { return NULL; }

int GatewayLinks_TerminalBegin(uint64_t last, const uint8_t manifest[32], unsigned passed,
                               unsigned count, uint32_t error, uint32_t now)
{
    (void)last; (void)manifest; (void)passed; (void)count; (void)error;
    return Gateway_R3TerminalBegin(now);
}

int GatewayLinks_TerminalPoll(uint32_t now) { return Gateway_R3TerminalPoll(now); }
int GatewayLinks_Busy(void) { return 0; }
void GatewayLinks_SetBootEpoch(uint32_t boot_id) { r3_boot_epoch = (uint64_t)boot_id << 32; }
uint64_t GatewayLinks_BootEpoch(void) { return r3_boot_epoch; }
int GatewayLinks_ReadyToRun(void) { return Gateway_R3ReadyToRun(); }
int GatewayLinks_StartupLost(void) { return Gateway_State() == GW_FLOW_FAULT ? 1 : 0; }
void GatewayLinks_CommitStartup(void) { Gateway_R3CommitStartup(); }
void GatewayLinks_RequestStart(uint32_t now) { (void)now; }

int GatewayLinks_SeedInitial(const uint8_t p2_state[INIT_STATE_BYTES], uint64_t nonce, uint32_t now)
{
    (void)p2_state; (void)nonce; (void)now;
    return 0;
}

#if THREE_BOARD_IP570_DRIVE
GatewayBootIssue GatewayLinks_BootIssue(void)
{
    GatewayBootIssue issue;
    issue.event = g_r3_last_error ? "r3_abort" : "none";
    issue.stage = Gateway_R3BootStage();
    issue.port = 0U;
    issue.state = g_r3_gateway.step;
    issue.error = g_r3_last_error < 0 ? (unsigned)(-g_r3_last_error) : 0U;
    return issue;
}
GatewayBootIssue GatewayLinks_BootRetry(void) { return GatewayLinks_BootIssue(); }
GatewayBootIssue GatewayLinks_FirstReadyLoss(void) { return GatewayLinks_BootIssue(); }
unsigned GatewayLinks_BootStage(void) { return Gateway_R3BootStage(); }
void GatewayLinks_InitialTiming(uint16_t ticks[5], uint16_t attempts[4], uint32_t *stage)
{
    Gateway_R3InitialTiming(ticks, attempts, stage);
}
#endif
#else
/* Last modified: 2026-11-07 15:27:04 UTC+8. */
#include "hardware_links.h"
#include "gateway.h"
#include "session_wire.h"
#include "p1_link.h"
#include "usart2_p1.h"
#include "spi2_p2.h"
#include "gateway_config.h"
#include "records.h"
#if THREE_BOARD_IP570_DRIVE
#include "../HARDWARE/TIME/timebase.h"
#endif
#include <string.h>

typedef struct {
    const GatewayLinkRequest *request;
    uint8_t rx[WIRE_P2_TRANSFER_MAX_BYTES];
    uint32_t started, started_cycle;
} HardwarePending;
static HardwarePending lanes[GW_PORTS];
static uint8_t binding[32], fingerprints[2][32], terminal_manifest[32];
static uint64_t first_step, terminal_step;
static unsigned configured, uart_initialized, spi_initialized, terminal_active;
static uint32_t terminal_started;
static uint64_t boot_epoch_counter;
static uint32_t boot_sequence,boot_due,boot_sent,boot_stage_started,boot_healthy_at;
static unsigned boot_stage,boot_io,boot_done,boot_committed,boot_lost,boot_healthy,boot_check;
static uint8_t boot_tx[BOOT_BYTES],boot_rx[BOOT_BYTES];
static BootFrame boot_request;
#if THREE_BOARD_IP570_DRIVE
static GatewayBootIssue boot_issue, boot_check_issue, first_ready_loss, boot_retry;
GatewayBootIssue GatewayLinks_BootIssue(void) { return boot_issue; }
GatewayBootIssue GatewayLinks_BootRetry(void) { return boot_retry; }
GatewayBootIssue GatewayLinks_FirstReadyLoss(void) { return first_ready_loss; }
unsigned GatewayLinks_BootStage(void) { return boot_stage; }
static void note_boot_issue(const char *event, unsigned port, unsigned state, unsigned error)
{
    boot_issue.event=event;
    boot_issue.stage=boot_stage;
    boot_issue.port=port+1U;
    boot_issue.state=state;
    boot_issue.error=error;
    if (boot_done && boot_check) { boot_check_issue=boot_issue; }
}
static void save_ready_loss(void)
{
    if (!first_ready_loss.event) { first_ready_loss=boot_check_issue; }
}
static unsigned initial_stage;
static uint64_t initial_nonce;
static uint8_t initial_p2[INIT_STATE_BYTES];
static uint16_t initial_ticks[5], initial_attempts[4];
void GatewayLinks_InitialTiming(uint16_t ticks[5], uint16_t attempts[4], uint32_t *stage)
{
    memcpy(ticks,initial_ticks,sizeof(initial_ticks));
    memcpy(attempts,initial_attempts,sizeof(initial_attempts));
    *stage=initial_stage;
}
#endif
static void boot_new_stage(uint32_t now);
void GatewayLinks_SetBootEpoch(uint32_t boot_id) { boot_epoch_counter=(uint64_t)boot_id<<32; }
uint64_t GatewayLinks_BootEpoch(void) { return boot_epoch_counter; }
int GatewayLinks_ReadyToRun(void) {
    return boot_done && boot_healthy && !boot_io && !boot_check && !boot_lost
#if THREE_BOARD_IP570_DRIVE
        && initial_stage==5U
#endif
        ;
}
void GatewayLinks_CommitStartup(void) { boot_committed=1U; }
void GatewayLinks_RequestStart(uint32_t now)
{
#if THREE_BOARD_IP570_DRIVE
    if (initial_stage && initial_stage<5U) { return; }
#endif
    if (boot_check || boot_io) { return; }
    boot_healthy=0U; boot_check=1U; boot_new_stage(now);
}
int GatewayLinks_StartupLost(void) { return boot_lost!=0U; }
int GatewayLinks_SeedInitial(const uint8_t p2_state[INIT_STATE_BYTES], uint64_t nonce, uint32_t now)
{
#if THREE_BOARD_IP570_DRIVE
    if (!boot_done || !boot_healthy || boot_io || boot_check || boot_lost || initial_stage || !p2_state) { return -1; }
    memcpy(initial_p2,p2_state,sizeof(initial_p2)); initial_nonce=nonce;
    initial_ticks[0]=Timebase_Microseconds();
    initial_stage=1U; boot_healthy=0U; boot_due=boot_stage_started=now;
    return 0;
#else
    (void)p2_state; (void)nonce; (void)now; return -1;
#endif
}

static void stop(void *context)
{
    (void)context;
    GatewayUart2_Stop();
    SPI2P2_Stop();
    memset(lanes, 0, sizeof(lanes));
    uart_initialized = spi_initialized = terminal_active = 0U; boot_io=0U;
}

int GatewayLinks_Busy(void)
{
    return lanes[0].request != NULL || lanes[1].request != NULL || terminal_active;
}
int GatewayLinks_Configure(const uint8_t full_binding[32], uint64_t first,
                            const uint8_t boot_fingerprints[2][32])
{
    if (GatewayLinks_Busy() || full_binding == NULL || boot_fingerprints == NULL || first == UINT64_MAX) { return -1; }
    memcpy(binding, full_binding, sizeof(binding));
    memcpy(fingerprints, boot_fingerprints, sizeof(fingerprints));
    first_step = first; configured = 1U;
    ++boot_epoch_counter;
    if (!boot_epoch_counter) { ++boot_epoch_counter; }
    boot_stage=boot_io=boot_done=boot_committed=boot_lost=boot_healthy=boot_check=0U;
#if THREE_BOARD_IP570_DRIVE
    initial_stage=0U;
    memset(initial_ticks,0,sizeof(initial_ticks));
    memset(initial_attempts,0,sizeof(initial_attempts));
#endif
    boot_due=boot_stage_started=boot_healthy_at=0U;
    ++boot_sequence;
    Records_Progress(PROGRESS_CONNECT_P1);
    return 0;
}

static int uart_start(HardwarePending *lane, uint32_t now)
{
    const GatewayLinkRequest *request = lane->request;
    unsigned tx_length = request->tx_length, rx_length = request->rx_length;
    if (!uart_initialized) {
        if (GatewayUart2_Init() != 0) { return -1; }
        uart_initialized = 1U;
    }
    if (request->kind==GW_IO_DRIVE_CORRECTION) {
#if THREE_BOARD_IP570_STATE3
        if (tx_length!=(IP570_SCHEDULE_REPLAY ? CLIENT_DRIVE_CORRECTION_ACK_BYTES : 0U) ||
            rx_length!=CLIENT_DRIVE_CORRECTION_ACK_BYTES) { return -1; }
#else
        if (tx_length!=CLIENT_DRIVE_CORRECTION_BYTES || rx_length!=CLIENT_DRIVE_CORRECTION_ACK_BYTES) { return -1; }
#endif
    } else if (request->kind!=GW_IO_INPUT ||
               tx_length!=CLIENT_UART_INPUT_BYTES || rx_length!=CLIENT_UART_RESULT_BYTES) { return -1; }
    /* The acquired request remains immutable through TC or synchronous stop. */
    if (GatewayUart2_Receive(lane->rx, (uint16_t)rx_length) != 0) { return -1; }
    if (tx_length && GatewayUart2_Send(request->tx, (uint16_t)tx_length) != 0) { return -1; }
    lane->started = now; lane->started_cycle = RuntimeClock_WallCycles();
    return 0;
}

static int spi_start(HardwarePending *lane, uint32_t now)
{
    const GatewayLinkRequest *request = lane->request;
    unsigned length;
    if (!spi_initialized) {
        if (SPI2P2_Init() != 0) { return -1; }
        spi_initialized = 1U;
    }
    switch (request->kind) {
    case GW_IO_PERMIT: case GW_IO_QUERY: length = WIRE_P2_COMPACT_OVERHEAD; break;
    case GW_IO_MATERIAL: length = WIRE_P2_COMPACT_MAX_BYTES; break;
    case GW_IO_RESULT: length = WIRE_P2_COMPACT_RESULT_BYTES; break;
    case GW_IO_CREDIT: length = WIRE_P2_COMPACT_STATUS_BYTES; break;
#if THREE_BOARD_IP570_STATE3
    case GW_IO_DRIVE_CORRECTION: length = WIRE_P2_DRIVE_SHARE_BYTES; break;
#endif
    default: return -1;
    }
    if ((request->tx_length && (request->tx_length != length || request->rx_length)) ||
        (!request->tx_length && request->rx_length != length)) { return -1; }
    /* issue() zeroes the entire request, including dummy clocks for reads. */
    lane->started = now; lane->started_cycle = RuntimeClock_WallCycles();
    return SPI2P2_Start(request->tx, lane->rx, (uint16_t)length, now,
                        GW_LINK_TIMEOUT_MS);
}

static void complete(enum GatewayPort port, int success, uint32_t now)
{
    HardwarePending *lane = &lanes[port];
    const GatewayLinkRequest *request = lane->request;
    uint32_t token = request->token;
    size_t length = request->rx_length;
    const uint8_t *data = request->kind == GW_IO_BIND ? binding : lane->rx;
    if (port == GW_PORT_P2 && request->kind != GW_IO_BIND) {
        Records_MetricMax(GW_METRIC_SPI2_TRANSACTION, RuntimeClock_WallCycles() - lane->started_cycle);
    }
    if (!success) {
        Records_LinkFault(port, port == GW_PORT_P1 ? g_gateway_uart_error : g_spi2_p2.error,
                            port == GW_PORT_P2 ? g_spi2_p2.transferred : 0U, now);
        if (port == GW_PORT_P1) {
            Records_LinkRegisters(g_gateway_uart_fault[0], g_gateway_uart_fault[1],
                                    g_gateway_uart_fault[2], g_gateway_uart_fault[3]);
        } else {
            Records_LinkRegisters(g_spi2_p2.fault_sr, g_spi2_p2.fault_dma_flags,
                                    g_spi2_p2.fault_rx_remaining, g_spi2_p2.fault_tx_remaining);
        }
    }
    lane->request = NULL;
    /* A failing completion synchronously stops the adapter and invalidates all lanes. */
    (void)Gateway_LinkComplete(port, token, success ? data : NULL, success ? length : 0U, success, now);
}

/* Startup v2 uses the same fixed-length typed frame in both directions. SPI replies
 * are pipelined: resend the SAME request until its echoed sequence is observed.
 * READY-high is admissible at first contact because no untyped read is issued. */
static unsigned boot_port(void)
{
    static const uint8_t ports[10]={0,1,1,0,0,1,1,0,0,1};
    return boot_done?boot_check-1U:ports[boot_stage];
}
static unsigned boot_command_kind(void)
{
    static const uint8_t commands[10]={BOOT_CONNECT,BOOT_CONNECT,BOOT_PEER,BOOT_PEER,
        BOOT_STATUS,BOOT_STATUS,BOOT_PREPARE,BOOT_PREPARE,BOOT_STATUS,BOOT_STATUS};
    return boot_done?BOOT_STATUS:commands[boot_stage];
}
static unsigned boot_target(void)
{
    static const uint8_t states[10]={BOOT_CONNECTED,BOOT_CONNECTED,BOOT_PEER_WAIT,BOOT_PEER_WAIT,
        BOOT_PEER_OK,BOOT_PEER_OK,BOOT_PREPARING,BOOT_PREPARING,BOOT_PREPARED,BOOT_PREPARED};
    return boot_done?
#if THREE_BOARD_IP570_DRIVE
        (initial_stage>=4U?BOOT_CONTROL_READY:BOOT_PREPARED):
#else
        BOOT_PREPARED:
#endif
        states[boot_stage];
}
static void boot_new_stage(uint32_t now)
{
    ++boot_sequence; boot_due=now; boot_stage_started=now; boot_io=0U;
#if THREE_BOARD_IP570_DRIVE
    boot_check_issue.event=NULL;
#endif
}
static void boot_drop_io(unsigned port)
{
    if (port==0U) { GatewayUart2_Stop(); uart_initialized=0U; }
    else { SPI2P2_Stop(); spi_initialized=0U; }
    boot_io=0U;
}
static uint32_t boot_retry_due(uint32_t now)
{
#if THREE_BOARD_IP570_DRIVE
    if (initial_stage==4U) { return now; }
#endif
    return now+250U;
}
static void report_boot_retry(const char *cause, unsigned port, unsigned state, unsigned error)
{
#if THREE_BOARD_IP570_DRIVE
    boot_retry=(GatewayBootIssue){cause,boot_stage,port+1U,state,error};
    Records_Progress(PROGRESS_LINK_RETRY);
#else
    (void)cause; (void)port; (void)state; (void)error;
    Records_Progress(PROGRESS_RETRY);
#endif
}
#if THREE_BOARD_IP570_DRIVE
static int initial_poll(uint32_t now)
{
    unsigned port=initial_stage==3U?0U:1U, i;
    if (now-boot_stage_started>=500U) { boot_drop_io(port); boot_lost=1U; return 0; }
    if (!boot_io) {
        memset(boot_tx,0,sizeof(boot_tx));
        boot_tx[0]=(uint8_t)(initial_stage==3U?INIT_P1:initial_stage==1U?INIT_P2_LO:INIT_P2_HI);
        for (i=0;i<8U;++i) { boot_tx[1U+i]=(uint8_t)(boot_epoch_counter>>(56U-8U*i)); }
        if (port==0U) {
            for (i=0;i<8U;++i) { boot_tx[9U+i]=(uint8_t)(initial_nonce>>(56U-8U*i)); }
        } else { memcpy(boot_tx+9U,initial_p2+INIT_PART_BYTES*(initial_stage-1U),INIT_PART_BYTES); }
        if (client_uart_seal(boot_tx,BOOT_BYTES)!=0) { boot_lost=1; return 0; }
        memset(boot_rx,0,sizeof(boot_rx));
        if (port==0U) {
            if (GatewayUart2_Init()!=0 || GatewayUart2_Receive(boot_rx,BOOT_BYTES)!=0 || GatewayUart2_Send(boot_tx,BOOT_BYTES)!=0) { boot_lost=1; return 0; }
            uart_initialized=1U;
        } else {
            if (SPI2P2_Start(boot_tx,boot_rx,BOOT_BYTES,now,500U)!=0) { return 0; }
        }
        ++initial_attempts[initial_stage-1U];
        boot_io=1U; boot_sent=now;
    }
    if (port==1U) { SPI2P2_Poll(now); }
    if ((port==0U?g_gateway_uart_error!=GW_UART_OK:g_spi2_p2.state==SPI2_FAULT) || now-boot_sent>=500U) {
        boot_drop_io(port); boot_lost=1U; return 0;
    }
    if (port==0U?(g_gateway_uart_rx!=GW_UART_DONE || g_gateway_uart_tx!=GW_UART_DONE):g_spi2_p2.state!=SPI2_DONE) { return 1; }
    boot_io=0U;
    if (client_uart_check(boot_rx,BOOT_BYTES)!=0 || boot_rx[0]!=boot_tx[0]+3U || memcmp(boot_rx+1,boot_tx+1,BOOT_BYTES-3U)!=0) { return 1; }
    initial_ticks[initial_stage]=Timebase_Microseconds();
    if (++initial_stage==4U) { boot_check=2U; boot_new_stage(now); }
    return 1;
}
#endif
static int boot_poll(uint32_t now)
{
    unsigned port,target;
    BootFrame reply;
#if THREE_BOARD_IP570_DRIVE
    if (initial_stage && initial_stage<4U) { return initial_poll(now); }
#endif
    if (boot_done && !boot_check) {
        if (now-boot_healthy_at<500U) { return 0; }
        boot_healthy=0U; boot_check=1U; boot_new_stage(now);
    }
    port=boot_port(); target=boot_target();
    if (!boot_stage_started) { boot_stage_started=now; boot_due=now; }
    if (now-boot_stage_started >= (boot_done?3000U:30000U)) {
#if THREE_BOARD_IP570_DRIVE
        if (boot_done) {
            if (!boot_check_issue.event) { note_boot_issue("status_timeout",port,0U,0U); }
            save_ready_loss();
        } else if (!boot_issue.event || boot_issue.stage!=boot_stage || boot_issue.port!=port+1U) {
            note_boot_issue("stage_timeout",port,0U,0U);
        }
#endif
        boot_drop_io(port);
        if (boot_done) { boot_lost=1U; return 0; }
        report_boot_retry("stage_timeout",port,0U,0U);
        ++boot_epoch_counter; boot_stage=0U; boot_new_stage(now);
        Records_Progress(PROGRESS_CONNECT_P1);
        return 1;
    }
    if (!boot_io) {
        if ((int32_t)(now-boot_due)<0) { return 0; }
        memset(&boot_request,0,sizeof(boot_request));
        boot_request.command=boot_command_kind(); boot_request.role=port+1U;
        boot_request.sequence=boot_sequence; boot_request.epoch=boot_epoch_counter;
        boot_encode(boot_tx,0U,&boot_request,fingerprints[port]);
        memset(boot_rx,0,sizeof(boot_rx));
        if (port==0U) {
            if (GatewayUart2_Init()!=0 || GatewayUart2_Receive(boot_rx,BOOT_BYTES)!=0 ||
                GatewayUart2_Send(boot_tx,BOOT_BYTES)!=0) {
                boot_drop_io(port); boot_due=boot_retry_due(now); return 0;
            }
            uart_initialized=1U;
        } else {
            if (!spi_initialized) {
                if (SPI2P2_Init()!=0) { boot_due=boot_retry_due(now); return 0; }
                spi_initialized=1U;
            }
            g_spi2_p2.synchronized=1U;
            if (SPI2P2_Start(boot_tx,boot_rx,BOOT_BYTES,now,500U)!=0) {
                boot_drop_io(port); boot_due=boot_retry_due(now); return 0;
            }
#if THREE_BOARD_IP570_DRIVE
            if (initial_stage==4U) { ++initial_attempts[3]; }
#endif
        }
        boot_io=1U; boot_sent=now;
    }
    if (port==1U) { SPI2P2_Poll(now); }
    if (now-boot_sent>=500U || (port==0U?g_gateway_uart_error!=GW_UART_OK:g_spi2_p2.state==SPI2_FAULT)) {
#if THREE_BOARD_IP570_DRIVE
        note_boot_issue(now-boot_sent>=500U?"io_timeout":"io_error",port,0U,
                        port==0U?(unsigned)g_gateway_uart_error:(unsigned)g_spi2_p2.error);
#endif
        boot_drop_io(port); boot_due=boot_retry_due(now); return 0;
    }
    if (port==0U ? (g_gateway_uart_rx!=GW_UART_DONE || g_gateway_uart_tx!=GW_UART_DONE) :
                  g_spi2_p2.state!=SPI2_DONE) {
        return port==1U && (g_spi2_p2.state==SPI2_SELECTED || g_spi2_p2.needs_poll);
    }
    boot_io=0U; boot_due=boot_retry_due(now);
    if (boot_decode(&reply,boot_rx,BOOT_BYTES,1U,port+1U,fingerprints[port])!=0) {
#if THREE_BOARD_IP570_DRIVE
        if (client_uart_check(boot_rx,BOOT_BYTES)!=0) {
            note_boot_issue("bad_crc",port,0U,0U);
        } else if (boot_rx[0]==BOOT_RESPONSE && boot_rx[3]==port+1U &&
                   memcmp(boot_rx+16U,fingerprints[port],16U)!=0) {
            note_boot_issue("fingerprint",port,boot_rx[32],boot_rx[33]);
        } else {
            note_boot_issue("invalid_header",port,boot_rx[0],boot_rx[1]);
        }
#endif
        return 1;
    }
    if (reply.sequence!=boot_sequence || reply.command!=boot_request.command) { return 1; }
    if (boot_request.command==BOOT_CONNECT && reply.epoch>=boot_epoch_counter &&
        (reply.epoch!=boot_epoch_counter || reply.state>BOOT_CONNECTED)) {
        /* Backup power may also have been removed from G alone. Negotiate past
         * the generation still held by a powered peer; never accept old READY. */
#if THREE_BOARD_IP570_DRIVE
        note_boot_issue("resync_epoch",port,reply.state,reply.error);
#endif
        if (reply.epoch==UINT64_MAX) { boot_lost=1U; return 0; }
        report_boot_retry("resync_epoch",port,reply.state,reply.error);
        boot_epoch_counter=reply.epoch+1U; boot_stage=0U; boot_new_stage(now);
        return 1;
    }
    if (reply.epoch!=boot_epoch_counter) { return 1; }
    if (reply.state<target || reply.error) {
        if ((reply.state==BOOT_WAIT || reply.error) && boot_request.command!=BOOT_CONNECT) {
#if THREE_BOARD_IP570_DRIVE
            note_boot_issue("peer_rejected",port,reply.state,reply.error);
            if (boot_done) { save_ready_loss(); }
#endif
            if (boot_done) { boot_lost=1U; }
            else {
                report_boot_retry("peer_rejected",port,reply.state,reply.error);
                ++boot_epoch_counter; boot_stage=0U; boot_new_stage(now);
            }
        }
        return 1;
    }
    if (boot_done) {
        if (boot_check==1U) { boot_check=2U; boot_new_stage(now); }
        else {
            boot_check=0U; boot_healthy=1U; boot_healthy_at=now;
#if THREE_BOARD_IP570_DRIVE
            if (initial_stage==4U) {
                initial_ticks[4]=Timebase_Microseconds();
                initial_stage=5U;
            }
#endif
        }
        return 1;
    }
    ++boot_stage;
    if (boot_stage==1U) { Records_Progress(PROGRESS_P1_OK); Records_Progress(PROGRESS_CONNECT_P2); }
    if (boot_stage==2U) { Records_Progress(PROGRESS_P2_OK); }
    if (boot_stage==6U) { Records_Progress(PROGRESS_PEER_OK); }
    if (boot_stage==10U) { boot_done=1U; boot_healthy=1U; boot_healthy_at=now; }
    else { boot_new_stage(now); }
    return 1;
}
static int poll(void *context, uint32_t now)
{
    unsigned port;
    int work = 0;
    (void)context;
    if (!configured) { return 0; }
    if (!boot_done) {
        for (port=0U;port<GW_PORTS;++port) {
            if (lanes[port].request==NULL) { lanes[port].request=Gateway_NextRequest((enum GatewayPort)port); }
            if (lanes[port].request==NULL) { return 0; }
            if (lanes[port].request->kind!=GW_IO_BIND || lanes[port].request->step!=first_step ||
                memcmp(lanes[port].request->binding,binding,32U)!=0) {
                complete((enum GatewayPort)port,0,now); return 0;
            }
        }
        work=boot_poll(now);
        if (boot_done) {
            for (port=0U;port<GW_PORTS;++port) {
                if (lanes[port].request!=NULL) { complete((enum GatewayPort)port,1,now); }
            }
        }
        return work;
    }
    if (!boot_committed && Gateway_State()==GW_FLOW_READY) { return boot_poll(now); }
    for (port = 0U; port < GW_PORTS; ++port) {
        HardwarePending *lane = &lanes[port];
        if (lane->request == NULL) {
            lane->request = Gateway_NextRequest((enum GatewayPort)port);
            if (lane->request == NULL) { continue; }
            if ((port == GW_PORT_P1 ? uart_start(lane, now) : spi_start(lane, now)) != 0) {
                complete((enum GatewayPort)port, 0, now); return 0;
            }
        }
        if (now - lane->started >= (GW_LINK_TIMEOUT_MS)) {
            complete((enum GatewayPort)port, 0, now); return 0;
        }
        if (port == GW_PORT_P1) {
            if (g_gateway_uart_error != GW_UART_OK) { complete(GW_PORT_P1, 0, now); return 0; }
            if (g_gateway_uart_rx == GW_UART_DONE &&
                (!lane->request->tx_length || g_gateway_uart_tx == GW_UART_DONE)) {
                complete(GW_PORT_P1,1,now); work=1;
            }
        } else {
            SPI2P2_Poll(now);
            if (g_spi2_p2.state == SPI2_FAULT) { complete(GW_PORT_P2, 0, now); return 0; }
            if (g_spi2_p2.state == SPI2_DONE) {
                complete(GW_PORT_P2,1,now); work=1;
            }
            if (g_spi2_p2.state == SPI2_SELECTED) { return GW_LINK_URGENT; }
            if (g_spi2_p2.needs_poll) { work = 1; }
        }
    }
    return work;
}
const GatewayLinkDriver *GatewayLinks_Driver(void)
{
    static const GatewayLinkDriver driver = {poll, stop, NULL};
    return &driver;
}
int GatewayLinks_TerminalBegin(uint64_t last, const uint8_t manifest[32], unsigned passed,
                                unsigned count, uint32_t error, uint32_t now)
{
    HardwarePending *lane = &lanes[0];
    if (GatewayLinks_Busy() || manifest == NULL || GatewayUart2_Init() != 0) { return -1; }
    if (session_wire_terminal(boot_tx, last, manifest, passed, count, error) != 0) { return -1; }
    memcpy(terminal_manifest, manifest, 32U); terminal_step = last;
    if (GatewayUart2_Receive(lane->rx, 27U) != 0 || GatewayUart2_Send(boot_tx, BOOT_BYTES) != 0) { return -1; }
    terminal_started = now; terminal_active = 1U;
    return 0;
}
int GatewayLinks_TerminalPoll(uint32_t now)
{
    int result;
    if (!terminal_active) { return -1; }
    if (g_gateway_uart_error != GW_UART_OK || now - terminal_started >= GW_LINK_TIMEOUT_MS) {
        GatewayUart2_Stop(); terminal_active = 0U; return -1;
    }
    if (g_gateway_uart_rx != GW_UART_DONE || g_gateway_uart_tx != GW_UART_DONE) { return 0; }
    result = session_wire_terminal_ack(lanes[0].rx, terminal_step, terminal_manifest) == 0 ? 1 : -1;
    GatewayUart2_Stop(); terminal_active = 0U;
    return result;
}

#endif
