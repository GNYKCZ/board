#include "hardware_links.h"
#include "gateway.h"
#include "session_wire.h"
#include "p1_link.h"
#include "usart2_p1.h"
#include "spi2_p2.h"
#include "gateway_config.h"
#include "records.h"
#include <string.h>

typedef struct {
    const GatewayLinkRequest *request;
    uint8_t tx[WIRE_P2_COMPACT_MAX_BYTES], rx[WIRE_P2_COMPACT_MAX_BYTES];
    uint32_t started;
    unsigned stage;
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
static void boot_new_stage(uint32_t now);
void GatewayLinks_SetBootEpoch(uint32_t boot_id) { boot_epoch_counter=(uint64_t)boot_id<<32; }
int GatewayLinks_ReadyToRun(void) { return boot_done && boot_healthy && !boot_io && !boot_check && !boot_lost; }
void GatewayLinks_CommitStartup(void) { boot_committed=1U; }
void GatewayLinks_RequestStart(uint32_t now)
{
    if (boot_check || boot_io) { return; }
    boot_healthy=0U; boot_check=1U; boot_new_stage(now);
}
int GatewayLinks_StartupLost(void) { return boot_lost!=0U; }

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
    if (request->kind!=GW_IO_INPUT || tx_length!=CLIENT_UART_INPUT_BYTES || rx_length!=CLIENT_UART_RESULT_BYTES) { return -1; }
    memcpy(lane->tx,request->tx,tx_length);
    if (GatewayUart2_Receive(lane->rx, (uint16_t)rx_length) != 0) { return -1; }
    if (GatewayUart2_Send(lane->tx, (uint16_t)tx_length) != 0) { return -1; }
    lane->started = now; lane->stage = 1U;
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
    memset(lane->tx, 0, sizeof(lane->tx));
        switch (request->kind) {
        case GW_IO_PERMIT: case GW_IO_QUERY: length = 19U; break;
        case GW_IO_MATERIAL: length = WIRE_P2_COMPACT_MAX_BYTES; break;
        case GW_IO_RESULT: length = WIRE_P2_COMPACT_RESULT_BYTES; break;
        case GW_IO_CREDIT: length = 31U; break;
        default: return -1;
        }
        if ((request->tx_length && (request->tx_length != length || request->rx_length)) ||
            (!request->tx_length && request->rx_length != length)) { return -1; }
        if (request->tx_length) { memcpy(lane->tx, request->tx, length); }
    lane->started = now; lane->stage = 1U;
    return SPI2P2_Start(lane->tx, lane->rx, (uint16_t)length, now,
                        GW_LINK_TIMEOUT_MS);
}

static void complete(enum GatewayPort port, int success, uint32_t now)
{
    HardwarePending *lane = &lanes[port];
    const GatewayLinkRequest *request = lane->request;
    uint32_t token = request->token;
    size_t length = request->rx_length;
    const uint8_t *data = request->kind == GW_IO_BIND ? binding : lane->rx;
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
    return boot_done?BOOT_PREPARED:states[boot_stage];
}
static void boot_new_stage(uint32_t now)
{
    ++boot_sequence; boot_due=now; boot_stage_started=now; boot_io=0U;
}
static void boot_drop_io(unsigned port)
{
    if (port==0U) { GatewayUart2_Stop(); uart_initialized=0U; }
    else { SPI2P2_Stop(); spi_initialized=0U; }
    boot_io=0U;
}
static int boot_poll(uint32_t now)
{
    unsigned port,target;
    BootFrame reply;
    if (boot_done && !boot_check) {
        if (now-boot_healthy_at<500U) { return 0; }
        boot_healthy=0U; boot_check=1U; boot_new_stage(now);
    }
    port=boot_port(); target=boot_target();
    if (!boot_stage_started) { boot_stage_started=now; boot_due=now; }
    if (now-boot_stage_started >= (boot_done?3000U:30000U)) {
        boot_drop_io(port);
        if (boot_done) { boot_lost=1U; return 0; }
        ++boot_epoch_counter; boot_stage=0U; boot_new_stage(now);
        Records_Progress(PROGRESS_RETRY); Records_Progress(PROGRESS_CONNECT_P1);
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
                boot_drop_io(port); boot_due=now+250U; return 0;
            }
            uart_initialized=1U;
        } else {
            if (!spi_initialized) {
                if (SPI2P2_Init()!=0) { boot_due=now+250U; return 0; }
                spi_initialized=1U;
            }
            g_spi2_p2.synchronized=1U;
            if (SPI2P2_Start(boot_tx,boot_rx,BOOT_BYTES,now,500U)!=0) {
                boot_drop_io(port); boot_due=now+250U; return 0;
            }
        }
        boot_io=1U; boot_sent=now;
    }
    if (port==1U) { SPI2P2_Poll(now); }
    if (now-boot_sent>=500U || (port==0U?g_gateway_uart_error!=GW_UART_OK:g_spi2_p2.state==SPI2_FAULT)) {
        boot_drop_io(port); boot_due=now+250U; return 0;
    }
    if (port==0U ? (g_gateway_uart_rx!=GW_UART_DONE || g_gateway_uart_tx!=GW_UART_DONE) :
                  g_spi2_p2.state!=SPI2_DONE) {
        return port==1U && (g_spi2_p2.state==SPI2_SELECTED || g_spi2_p2.needs_poll);
    }
    boot_io=0U; boot_due=now+250U;
    if (boot_decode(&reply,boot_rx,BOOT_BYTES,1U,port+1U,fingerprints[port])!=0 ||
        reply.sequence!=boot_sequence || reply.command!=boot_request.command) { return 1; }
    if (boot_request.command==BOOT_CONNECT && reply.epoch>=boot_epoch_counter &&
        (reply.epoch!=boot_epoch_counter || reply.state>BOOT_CONNECTED)) {
        /* Backup power may also have been removed from G alone. Negotiate past
         * the generation still held by a powered peer; never accept old READY. */
        if (reply.epoch==UINT64_MAX) { boot_lost=1U; return 0; }
        boot_epoch_counter=reply.epoch+1U; boot_stage=0U; boot_new_stage(now);
        Records_Progress(PROGRESS_RETRY); return 1;
    }
    if (reply.epoch!=boot_epoch_counter) { return 1; }
    if (reply.state<target || reply.error) {
        if ((reply.state==BOOT_WAIT || reply.error) && boot_request.command!=BOOT_CONNECT) {
            if (boot_done) { boot_lost=1U; }
            else { ++boot_epoch_counter; boot_stage=0U; boot_new_stage(now); Records_Progress(PROGRESS_RETRY); }
        }
        return 1;
    }
    if (boot_done) {
        if (boot_check==1U) { boot_check=2U; boot_new_stage(now); }
        else { boot_check=0U; boot_healthy=1U; boot_healthy_at=now; }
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
            if (g_gateway_uart_rx == GW_UART_DONE && g_gateway_uart_tx == GW_UART_DONE) {
                complete(GW_PORT_P1,1,now); work=1;
            }
        } else {
            SPI2P2_Poll(now);
            if (g_spi2_p2.state == SPI2_FAULT) { complete(GW_PORT_P2, 0, now); return 0; }
            if (g_spi2_p2.state == SPI2_DONE) {
                complete(GW_PORT_P2,1,now); work=1;
            }
            if (g_spi2_p2.state == SPI2_SELECTED) { work = 1; }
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
    if (session_wire_terminal(lane->tx, last, manifest, passed, count, error) != 0) { return -1; }
    memcpy(terminal_manifest, manifest, 32U); terminal_step = last;
    if (GatewayUart2_Receive(lane->rx, 27U) != 0 || GatewayUart2_Send(lane->tx, BOOT_BYTES) != 0) { return -1; }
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
