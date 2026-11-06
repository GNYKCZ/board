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
#include <string.h>
#include "peer_profile.inc"

enum { HELLO, SEED, PREFIX1, PREFIX2, WAIT_INPUT, SUFFIX1, SUFFIX2,
       TRUNCATE, READY1, READY2, SNAPSHOT, WAIT_OUTPUT, FINISHED, WAIT_GATEWAY };
enum { UART_INPUT_RX=4, UART_BUSY,
       UART_OUTPUT_TX, UART_TERMINAL_RX, UART_TERMINAL_TX };
enum { SPI_COMMAND=0, SPI_STATUS_TX=3, SPI_RESULT_WAIT, SPI_RESULT_TX };
volatile PeerServiceDiagnostics g_peer_service;
static RoundRuntime runtime;
#if BOARD_ROLE_P1
static MaterialPool pool;
static uint8_t pending_input[41];
#else
static P2Client client;
#endif
static FieldElement words[49], own[5], ahead_prefix[30];
static unsigned ahead_prefix_count;
static WireSeedStream stream;
static unsigned seed_index, armed, round_active, seed_valid, seed_ahead;
static uint64_t seed_step;
static uint32_t round_started, waiting_started;
#if !BOARD_ROLE_P1
static uint16_t peer_ended_us;
#endif
static uint8_t application[WIRE_MAX_TX_BYTES];
static size_t application_length;
static uint8_t boot_reply[BOOT_BYTES];
static uint64_t boot_epoch;
static uint32_t boot_last_sequence;
static unsigned boot_started;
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
    if (!seed_valid || seed_step!=runtime.step) { init_seed(runtime.step); }
    seed_ahead=0U;
    g_peer_service.phase=SEED;
}
/* One bounded candidate, using words only after current U/V borrowing ended. */
static int seed_candidate(void)
{
    int result;
    unsigned count=BOARD_ROLE_P1?49U:36U;
    if (seed_index==count) { return 1; }
    result=wire_seed_field(&stream,&words[seed_index]);
    if (result<0) { return -1; }
    if (!result) { return 0; }
    if (seed_ahead && seed_index<30U) {
        if (field_sub(&ahead_prefix[seed_index],&runtime.matrix[seed_index],&words[seed_index])!=0) { return -1; }
        ++ahead_prefix_count;
    }
    return ++seed_index==count?1:0;
}
static int seed_poll(void)
{
    int result=seed_candidate();
    if (result<0) { return -1; }
    if (!result) { return 0; }
#if BOARD_ROLE_P1
    {
        RuntimeCorrection correction;
        unsigned i;
        memcpy(correction.w,words+36U,sizeof(correction.w));
        for (i=0U;i<8U;++i) { correction.masks[i/2U][i%2U]=words[41U+i]; }
        if (material_stage(&pool,peer_binding,runtime.step,&correction)!=0) { return -1; }
    }
#endif
    if (runtime_start_cached(&runtime,runtime.step,words,words+30U,application,sizeof(application),&application_length,
                             ahead_prefix_count==30U?ahead_prefix:NULL)!=0) {
        return -1;
    }
    if (ahead_prefix_count==30U) { ++g_peer_service.ahead_prefix_hits; }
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
        length=message==WIRE_PREFIX?553U:message==WIRE_SUFFIX?41U:message==WIRE_TRUNCATION?73U:9U;
        if (sender(phase)==role || phase==PREFIX1 || phase==SUFFIX1) {
            if ((message==WIRE_READY || message==WIRE_TRUNCATION) &&
                runtime_emit(&runtime,message,application,sizeof(application),&application_length)!=0) { return -1; }
            if (application_length!=length) { return -1; }
            memcpy(g_spi_tx,application,length);
        } else { memset(g_spi_tx,0,length); }
    }
    crc=wire_crc16_ccitt_false(g_spi_tx,length);
    g_spi_tx[length]=(uint8_t)(crc>>8); g_spi_tx[length+1U]=(uint8_t)crc;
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
        if (phase==PREFIX1 || phase==SUFFIX1) {
            /* Both DMA directions complete: publish TX completion before RX. */
            if (runtime_sent(&runtime,message,runtime.step)!=0 ||
                runtime_peer(&runtime,g_spi_rx,length)!=0) { return -1; }
        } else if (sender(phase)==role) {
            if (runtime_sent(&runtime,message,runtime.step)!=0) { return -1; }
        } else if (runtime_peer(&runtime,g_spi_rx,length)!=0) { return -1; }
    }
    if (phase==PREFIX1) {
        g_peer_service.phase=WAIT_INPUT;
        if (!boot_started) { g_peer_service.boot_state=BOOT_PREPARED; }
        g_peer_service.bound=1U;
        /* sc_open_prefix released current U/V. Reuse that buffer for next step,
           while DMA/online phases own their independent data and buffers. */
        if (g_peer_service.row+1U<24U) { init_seed(runtime.step+1U); seed_ahead=1U; }
    } else if (phase==SUFFIX1) { g_peer_service.phase=TRUNCATE; }
    else if (phase==READY2) {
        unsigned i;
        for (i=0U;i<4U;++i) { own[i]=runtime.state[i]; }
        own[4]=runtime.output;
#if BOARD_ROLE_P1
        if (runtime_emit(&runtime,WIRE_OUTPUT,g_client_tx,sizeof(g_client_tx),&application_length)!=0 ||
            application_length!=25U || client_uart_seal(g_client_tx,27U)!=0 ||
            GatewayUart2_Receive(g_client_rx,43U)!=0 ||
            GatewayUart2_Send(g_client_tx,27U)!=0) { return -1; }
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
    /* Local-only logging occurs after the output transport completed. */
    if (test_records_append_local(&g_test_records,peer_first+g_peer_service.row,own,
                                 runtime.state_version==peer_first+g_peer_service.row+1U)!=0) { return -1; }
    if (elapsed>g_peer_service.max_round_ms) { g_peer_service.max_round_ms=elapsed; }
    round_active=0U; waiting_started=g_board.systick_ms;
#if BOARD_ROLE_P1
    if (g_gateway_uart_rx!=GW_UART_ACTIVE && g_gateway_uart_rx!=GW_UART_DONE) { return -1; }
#endif
    if (++g_peer_service.row==24U) {
#if BOARD_ROLE_P1
        g_peer_service.uart_phase=UART_TERMINAL_RX;
#else
        if (test_records_finish(&g_test_records)!=0) { return -1; }
        finish(0U);
#endif
        return 0;
    }
#if BOARD_ROLE_P1
    g_peer_service.uart_phase=UART_INPUT_RX;
#else
    if (p2_client_prepare_measurement(&client,runtime.step)!=0 || listen_command()!=0) { return -1; }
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
    if (!boot_started && (g_client_rx[0]==BOOT_REQUEST || g_peer_service.boot_state!=BOOT_PREPARED)) {
        (void)boot_command(g_client_rx,BOOT_BYTES);
        if (GatewayUart2_Receive(g_client_rx,BOOT_BYTES)!=0) { return -1; }
        return 1;
    }
    if (state==UART_INPUT_RX && !g_peer_service.input_pending) {
        if (client_uart_check(g_client_rx,43U)!=0 || g_client_rx[0]!=WIRE_INPUT) { return -1; }
        memcpy(pending_input,g_client_rx,41U);
        boot_started=1U; g_peer_service.boot_state=BOOT_RUNNING;
        g_peer_service.uart_phase=UART_BUSY;
        g_peer_service.input_pending=1U; round_active=1U; round_started=g_board.systick_ms;
        return 1;
    }
    if (state==UART_TERMINAL_RX) {
        uint8_t expected[43];
        if (session_wire_terminal(expected,peer_first+23U,peer_manifest,1U,24U,0U)!=0 ||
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
            if (!boot_started && (data[0]==BOOT_REQUEST || g_peer_service.boot_state!=BOOT_PREPARED)) {
                if (PeerSPI2_Release()!=0) { return -1; }
                (void)boot_command(data,received);
                if (listen_command()!=0) { return -1; }
                return 1;
            } else {
                int status=p2_client_receive(&client,data,received);
                if (status<0 || PeerSPI2_Release()!=0) { return -1; }
                if (status==1) {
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
#endif
    memset(words,0,sizeof(words)); memset(&stream,0,sizeof(stream));
    memset((void *)&g_peer_service,0,sizeof(g_peer_service));
    g_peer_service.phase=WAIT_GATEWAY; g_peer_service.boot_error=error;
    g_peer_service.uart_phase=UART_INPUT_RX;
    armed=round_active=boot_started=seed_valid=seed_ahead=ahead_prefix_count=0U;
#if BOARD_ROLE_P1
    boot_reply_pending=0U;
#endif
    waiting_started=g_board.systick_ms;
    (void)test_records_begin(&g_test_records,BOARD_ROLE_P1?1U:2U,peer_manifest);
}
static int prepare_runtime(void)
{
    FieldElement initial[34];
    if (load(initial,peer_initial_bytes,34U)!=0) { return 11; }
    if (runtime_init(&runtime,BOARD_ROLE_P1?WIRE_P1:WIRE_P2,peer_first,initial,initial+30U,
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
        if (!error) { start_seed(); }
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
        if (seed_poll()!=0) { finish(500U); return 0; }
        work=1;
    }
    if (g_peer_service.phase==WAIT_INPUT && g_peer_service.input_pending) {
#if BOARD_ROLE_P1
        status=runtime_input(&runtime,pending_input,sizeof(pending_input),application,sizeof(application),&application_length);
#else
        status=p2_client_apply_input(&client,application,sizeof(application),&application_length);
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
    if (seed_ahead && g_peer_service.phase!=SEED && seed_index<(BOARD_ROLE_P1?49U:36U)) {
        if (seed_candidate()<0) { finish(500U); return 0; }
        work=1;
    }
    if (g_transport[TRANSPORT_SPI].state==TRANSPORT_ACTIVE) { work=1; }
    return work;
}
