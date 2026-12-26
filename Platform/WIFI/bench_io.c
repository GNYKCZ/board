/* Live52 transport adapter for the separate WifiBench target. Single main-loop owner. */
#include "../../ESP32/BenchLink.h"
#include "usart2_p1.h"
#include "session_wire.h"
#if WIFI_COMPACT
#include "p1_link.h"
#if !IP570_SCHEDULE_REPLAY || !WIFI_PIPELINE || !THREE_BOARD_IP570_STATE3 || IP570_SCHEDULE_B || SC_DRIVE_NO_CORRECTION
#error Compact is only for motor-disabled state3 schedule C replay
#endif
enum {
    ReadyBytes=WIRE_HEADER_BYTES+2U,
    SuffixBytes=ReadyBytes+2U*FIELD_BYTES,
    TruncBytes=ReadyBytes+SC_STATE*FIELD_BYTES,
    ResponseBytes=SuffixBytes+TruncBytes+ReadyBytes
};
typedef char CompactShape[(ResponseBytes==193 && ResponseBytes<=(unsigned)BL_MAX)?1:-1];
#endif
#if WIFI_ROLE == 0
#if WIFI_TURN
#include "gateway.h"
#endif
#include "spi2_p2.h"
#include "records.h"
#else
#include "peer_service.h"
#include "board_transport.h"
#include "peer_spi2.h"
#endif
#include "bench_io.h"
#if WIFI_PIPELINE
#include "stm32_bridge.h"
#endif

volatile unsigned g_wifi_fault, g_wifi_online, g_wifi_cells, g_wifi_sent, g_wifi_received;
typedef struct { const uint8_t *data; unsigned size; } Pending;
static Pending tx[4];
#if IP570_PEER_WIRED
#include "../../Hybrid/replica_wire.h"
/* The result remains owned by the original sender until the final SPI1
 * transfer. During this interval WAIT_OUTPUT owns the idle SPI2 lane. */
enum { CopyIdle, CopySeal, CopyExchange, CopyReturn };
static unsigned copy_phase,copy_lane;
static uint32_t copy_start;
static void copy_poll(void)
{
    if (!copy_phase) return;
    if (g_board.systick_ms-copy_start>=16U) { WifiFail(46); return; }
    if (copy_phase!=CopyExchange) return;
    Transport_Poll();
    if (g_transport.state==TRANSPORT_FAULT) { WifiFail(47); return; }
    if (g_transport.state!=TRANSPORT_DONE) return;
    if (g_transport.transferred!=CopyBytes || Transport_Release() ||
        !copy_valid(g_spi_rx,3-WIFI_ROLE,g_peer_service.row) ||
        bl32(g_spi_rx+4)!=bl32(g_spi_tx+4)) { WifiFail(48); return; }
    tx[copy_lane].data=g_spi_rx;
    tx[copy_lane].size=CopyBytes;
    copy_phase=CopyReturn;
}
#endif
static unsigned waiting[4];
#ifndef IP570_DIRECT_LINK
static unsigned sending, sent, assembling, received, total;
static uint16_t txSeq,rxSeq;
static unsigned awaitingSyncTail;
#endif
#if WIFI_REFILL_WINDOW
#if !WIFI_PIPELINE || !WIFI_REPLAY_WIZARD || !IP570_SCHEDULE_REPLAY || WIFI_ROLE==1
#error Refill window requires the matching G and P2 motor-disabled replay
#endif
/* Window completes three fragments locally. Burst completes all four
 * locally and groups them with QUERY for remote inventory validation.
 * Only a validated inventory response from P2 can commit stock. */
typedef char RefillShape[(SC_REFILL_FRAGMENTS==4 && WIRE_P2_COMPACT_MAX_BYTES<=BL_SMALL)?1:-1];
static int local_write(const uint8_t *p,unsigned n)
{
    /* QUERY and PERMIT already require a real, validated STATUS or RESULT
     * before the next transaction. Elide only their redundant SPI receipt. */
    int fragment=n==WIRE_P2_COMPACT_MAX_BYTES && p[0]>=WIRE_P2_COMPACT_FRAGMENT &&
                 p[0]<WIRE_P2_COMPACT_FRAGMENT+SC_REFILL_FRAGMENTS
#if !WIFI_BURST
                 -1U
#endif
                 ;
    int request=n==WIRE_P2_COMPACT_OVERHEAD &&
                (p[0]==WIRE_P2_COMPACT_QUERY || p[0]==WIRE_P2_COMPACT_PERMIT);
#if WIFI_COMPACT
    /* The next validated P1 prefix ACK requires P2 to have consumed this
     * state share. Keep that barrier and retire only the SPI byte receipt. */
    if (n==CLIENT_DRIVE_CORRECTION_BYTES && p[0]==CLIENT_DRIVE_SHARE_TAG) request=1;
#endif
    if (!fragment && !request) return 0;
    return blCrc(p,n-2U)==((unsigned)p[n-2U]<<8 | p[n-1U]);
}
#endif
#if WIFI_REFILL_WINDOW && WIFI_ROLE==2
/* The main loop consumes all commands, including permits, in wire order. */
#if WIFI_BURST
/* Four original fragments and one inventory query. No stock is committed
 * on a local write. Only the decoded matching STATUS can commit stock. */
enum { Window=5 };
#else
enum { Window=4 };
#endif
static uint8_t slots[Window][BL_SMALL], lengths[Window];
static unsigned head,depth;
#else
static uint8_t small[BL_SMALL];
#endif
#if WIFI_ROLE != 0 && !defined(IP570_DIRECT_LINK) && !IP570_PEER_WIRED
static uint8_t large[BL_MAX];
#if WIFI_PIPELINE
#if !WIFI_REPLAY_WIZARD || !IP570_SCHEDULE_REPLAY
#error Pipeline adapter requires a matched motor-disabled replay
#endif
static unsigned localPadding;
#if WIFI_COMPACT && WIFI_ROLE==2
/* The adapter owns each submitted subframe before runtime_sent may reuse
 * g_spi_tx. Only the complete bundle goes on the air. */
static uint8_t response[ResponseBytes];
static unsigned staged;
#elif WIFI_COMPACT && WIFI_ROLE==1
static unsigned cursor;
#endif
#else
static uint8_t dummy[3];
#endif
#endif
static uint8_t *storage(unsigned kind)
{
#if WIFI_ROLE != 0 && !defined(IP570_DIRECT_LINK) && !IP570_PEER_WIRED
    if (kind==BL_PEER) return large;
#else
    (void)kind;
#endif
#if WIFI_REFILL_WINDOW && WIFI_ROLE==2
    return slots[(head+depth)%Window];
#else
    return small;
#endif
}
#if WIFI_ROLE == 0
static uint8_t second[BL_SMALL];
#endif
static uint8_t *inbox(unsigned kind)
{
#if WIFI_ROLE == 0
    if (kind==BL_P2) return second;
#endif
    return storage(kind);
}
static int offer(unsigned kind,const uint8_t *data,unsigned n)
{
    if (g_wifi_fault || tx[kind].size || !data || !n || n>(kind==BL_PEER?BL_MAX:BL_SMALL)) return -1;
    tx[kind].data=data; tx[kind].size=n;
    return 0;
}

#if WIFI_ROLE != 2
volatile enum GatewayUartState g_gateway_uart_rx,g_gateway_uart_tx;
volatile enum GatewayUartError g_gateway_uart_error;
volatile uint32_t g_gateway_uart_fault[4];
static uint8_t *uartRx;
static unsigned uartLen;
void GatewayUart2_Stop(void)
{
    if (tx[BL_UART].size) WifiFail(11);
    g_gateway_uart_rx=g_gateway_uart_tx=GW_UART_IDLE;
}
int GatewayUart2_Init(void) { GatewayUart2_Stop(); return g_wifi_fault?-1:0; }
int GatewayUart2_Receive(uint8_t *p,uint16_t n)
{
    if (!p || !n || n>BL_SMALL || g_gateway_uart_rx==GW_UART_ACTIVE || g_wifi_fault) return -1;
    uartRx=p; uartLen=n; g_gateway_uart_rx=GW_UART_ACTIVE; return 0;
}
int GatewayUart2_Send(const uint8_t *p,uint16_t n)
{
    if (offer(BL_UART,p,n)) return -1;
    g_gateway_uart_tx=GW_UART_ACTIVE; return 0;
}
void GatewayUart2_RxIRQ(void) { WifiFail(12); }
void GatewayUart2_TxIRQ(void) { WifiFail(12); }
void GatewayUart2_USARTIRQ(void) { WifiFail(12); }
#endif

#if WIFI_ROLE == 0
volatile Spi2Diagnostics g_spi2_p2;
static uint8_t *p2Rx;
static unsigned shortAck;
#if WIFI_REFILL_WINDOW
static unsigned localWrite;
#endif
void SPI2P2_Stop(void)
{
    if (tx[BL_P2].size) WifiFail(13);
    g_spi2_p2.state=SPI2_IDLE;
}
int SPI2P2_Init(void) { SPI2P2_Stop(); return g_wifi_fault?-1:0; }
int SPI2P2_Start(const uint8_t *p,uint8_t *rx,uint16_t n,uint32_t now,uint32_t budget)
{
    if (!p || !rx || !n || n>BL_SMALL || g_wifi_fault || g_spi2_p2.state==SPI2_ACTIVE) return -1;
    /* P2 pushes an explicit result as soon as its owner arms it. A read
     * consumes that ordered reply without transmitting SPI clock padding. */
    if (p[0]) {
        if (offer(BL_P2,p,n)) return -1;
    } else {
        for (unsigned i=0;i<n;++i) if (p[i]) return -1;
    }
    shortAck=p[0] && n!=BOOT_BYTES;
#if WIFI_REFILL_WINDOW
    localWrite=local_write(p,n);
#endif
    p2Rx=rx; g_spi2_p2.length=n; g_spi2_p2.transferred=0;
    g_spi2_p2.started=now; g_spi2_p2.budget=budget; g_spi2_p2.state=SPI2_ACTIVE;
    return 0;
}
void SPI2P2_Poll(uint32_t now)
{
    if (g_spi2_p2.state==SPI2_ACTIVE && now-g_spi2_p2.started>=g_spi2_p2.budget) WifiFail(14);
}
#if WIFI_PIPELINE && !defined(WIFI_MODEL) && !defined(IP570_DIRECT_LINK)
void SPI2P2_RxIRQ(void) { BridgeSPI_DmaIRQ(); }
void SPI2P2_TxIRQ(void) { BridgeSPI_DmaIRQ(); }
void SPI2P2_ErrorIRQ(void) { WifiFail(15); }
void SPI2P2_ReadyIRQ(void) { BridgeSPI_ReadyIRQ(); }
#else
void SPI2P2_RxIRQ(void) { WifiFail(15); }
void SPI2P2_TxIRQ(void) { WifiFail(15); }
void SPI2P2_ErrorIRQ(void) { WifiFail(15); }
void SPI2P2_ReadyIRQ(void) { WifiFail(15); }
#endif
#elif !defined(IP570_DIRECT_LINK) && !IP570_PEER_WIRED
volatile TransportLane g_transport;
void Transport_Init(void) { memset((void*)&g_transport,0,sizeof(g_transport)); }
void Transport_Stop(void)
{
    if (tx[BL_PEER].size) WifiFail(16);
    g_transport.state=TRANSPORT_IDLE;
}
void Transport_Poll(void)
{
    if (g_transport.state==TRANSPORT_ARMED &&
        g_board.systick_ms-g_transport.started_ms>=g_transport.timeout_ms) WifiFail(17);
}
static void dispatch_peer(void)
{
#if WIFI_PIPELINE
    if (localPadding && g_transport.state==TRANSPORT_ARMED && !tx[BL_PEER].size) {
        /* Send-only phases use padding. Compact P2 stages truncation in
         * owned memory and waits for actual bundle DMA on its READY. */
        unsigned n=g_transport.expected;
        memset(g_spi_rx,0,n-2U);
        uint16_t crc=blCrc(g_spi_rx,n-2U);
        g_spi_rx[n-2U]=(uint8_t)(crc>>8); g_spi_rx[n-1U]=(uint8_t)crc;
        localPadding=0; g_transport.transferred=n; g_transport.state=TRANSPORT_DONE;
    } else
#endif
    if (waiting[BL_PEER] && g_transport.state==TRANSPORT_ARMED && !tx[BL_PEER].size) {
        unsigned n=g_transport.expected;
#if WIFI_PIPELINE
#if WIFI_COMPACT && WIFI_ROLE==1
        if (waiting[BL_PEER]==ResponseBytes) {
            unsigned expected=cursor==0?SuffixBytes:cursor==SuffixBytes?TruncBytes:ReadyBytes;
            if (n!=expected || cursor+n>ResponseBytes) { WifiFail(23); return; }
            memcpy(g_spi_rx,large+cursor,n);
            cursor+=n;
            if (cursor==ResponseBytes) cursor=0;
            /* Leave the buffer occupied until all three frames have gone
             * through the original CRC, tag, step and state checks. */
        } else if (cursor || n==SuffixBytes || n==TruncBytes || n==ReadyBytes) {
            WifiFail(23); return;
        } else
#endif
        {
            if (waiting[BL_PEER]!=n || !large[0]) { WifiFail(23); return; }
            memcpy(g_spi_rx,large,n);
        }
#else
        if (!large[0] && waiting[BL_PEER]==3 && bl16(large+1)==n) {
            memset(g_spi_rx,0,n);
            uint16_t crc=blCrc(g_spi_rx,n-2U);
            g_spi_rx[n-2U]=(uint8_t)(crc>>8); g_spi_rx[n-1U]=(uint8_t)crc;
        } else if (waiting[BL_PEER]==n && large[0]) memcpy(g_spi_rx,large,n);
        else { WifiFail(23); return; }
#endif
#if WIFI_COMPACT && WIFI_ROLE==1
        if (!cursor)
#endif
        waiting[BL_PEER]=0;
        g_transport.transferred=n; g_transport.state=TRANSPORT_DONE;
    }
}

int Transport_SPI_Arm(uint16_t n,uint32_t timeout)
{
    if (g_transport.state!=TRANSPORT_IDLE || n<3 || n>sizeof(g_spi_tx)) return -1;
#if WIFI_PIPELINE
    localPadding=0;
#endif
    if (!g_spi_tx[0]) {
        unsigned i;
        for (i=0;i<n-2U;++i) if (g_spi_tx[i]) return -1;
        uint16_t crc=blCrc(g_spi_tx,n-2U);
        if (g_spi_tx[n-2U]!=(crc>>8) || g_spi_tx[n-1U]!=(uint8_t)crc) return -1;
#if WIFI_PIPELINE
        /* Receive-only lane. Never consume the next real frame as padding. */
        if (n!=WIRE_HEADER_BYTES+2U && n!=WIRE_HEADER_BYTES+SC_STATE*FIELD_BYTES+2U) return -1;
#else
        dummy[0]=0; blPut16(dummy+1,n);
        if (offer(BL_PEER,dummy,sizeof(dummy))) return -1;
#endif
    } else {
#if WIFI_PIPELINE
        localPadding=g_spi_tx[0]==WIRE_TRUNCATION || g_spi_tx[0]==WIRE_READY;
#endif
#if WIFI_COMPACT && WIFI_ROLE==2
        if (g_spi_tx[0]==WIRE_SUFFIX) {
            if (n!=SuffixBytes || staged) return -1;
            memcpy(response,g_spi_tx,n);
            staged=n;
        } else if (g_spi_tx[0]==WIRE_TRUNCATION) {
            if (n!=TruncBytes || staged!=SuffixBytes) return -1;
            memcpy(response+staged,g_spi_tx,n);
            staged+=n;
        } else if (g_spi_tx[0]==WIRE_READY) {
            if (n!=ReadyBytes || staged!=SuffixBytes+TruncBytes) return -1;
            memcpy(response+staged,g_spi_tx,n);
            if (offer(BL_PEER,response,ResponseBytes)) return -1;
            staged=0;
        } else if (staged) return -1;
        else
#endif
        if (offer(BL_PEER,g_spi_tx,n)) return -1;
    }
    g_transport.expected=n; g_transport.started_ms=g_board.systick_ms;
    g_transport.timeout_ms=timeout; g_transport.state=TRANSPORT_ARMED;
#if WIFI_COMPACT
    /* A staged truncation or remaining receive subframe needs no SPI
     * progress. Never advance an outstanding TX ahead of WifiComplete. */
    dispatch_peer();
    if (g_wifi_fault) return -1;
#endif
    return 0;
}
int Transport_Release(void)
{
    if (g_transport.state!=TRANSPORT_DONE) return -1;
    g_transport.state=TRANSPORT_IDLE; return 0;
}
#if WIFI_PIPELINE && !defined(WIFI_MODEL)
void Transport_DMA_IRQHandler(unsigned channel) { (void)channel; BridgeSPI_DmaIRQ(); }
void Transport_Ready_IRQHandler(void) { BridgeSPI_ReadyIRQ(); }
#if WIFI_ROLE==2
void EXTI0_IRQHandler(void) { BridgeSPI_ReadyIRQ(); }
#endif
#else
void Transport_DMA_IRQHandler(unsigned channel) { (void)channel; WifiFail(18); }
void Transport_Ready_IRQHandler(void) { WifiFail(18); }
#endif
void Transport_SPI_IRQHandler(void) { WifiFail(18); }
void Transport_CS_IRQHandler(void) { WifiFail(18); }
#endif

#if WIFI_ROLE == 2
volatile PeerSpi2Diagnostics g_peer_spi2;
static uint8_t reply[BOOT_BYTES], command[BL_SMALL], nextReply[BL_SMALL];
static unsigned published;
void PeerSPI2_Stop(void) { g_peer_spi2.state=PEER_SPI2_IDLE; }
int PeerSPI2_Init(void) { PeerSPI2_Stop(); return g_wifi_fault?-1:0; }
int PeerSPI2_Listen(const uint8_t p[BOOT_BYTES])
{
    if (g_peer_spi2.state!=PEER_SPI2_IDLE || g_wifi_fault) return -1;
    if (p) memcpy(nextReply,p,BOOT_BYTES);
    else memset(nextReply,0,BOOT_BYTES);
    g_peer_spi2.transmitting=0; g_peer_spi2.state=PEER_SPI2_ARMED; return 0;
}
int PeerSPI2_Send(const uint8_t *p,size_t n)
{
    if (!p || !n || n>BL_SMALL || g_peer_spi2.state!=PEER_SPI2_IDLE || g_wifi_fault) return -1;
    memcpy(nextReply,p,n); published=0; g_peer_spi2.expected=n; g_peer_spi2.transmitting=1;
    g_peer_spi2.state=PEER_SPI2_ARMED; return 0;
}
const uint8_t *PeerSPI2_Data(void) { return command; }
int PeerSPI2_Release(void)
{
    if (g_peer_spi2.state!=PEER_SPI2_DONE) return -1;
    PeerSPI2_Stop(); return 0;
}
void PeerSPI2_CSIRQ(void) { WifiFail(19); }
void PeerSPI2_RxIRQ(void) { WifiFail(19); }
void PeerSPI2_TxIRQ(void) { WifiFail(19); }
void PeerSPI2_ErrorIRQ(void) { WifiFail(19); }
#endif

void WifiFail(unsigned why)
{
    if (!g_wifi_fault) g_wifi_fault=why;
    g_wifi_online=0;
#if WIFI_ROLE != 2
    g_gateway_uart_error=GW_UART_LINE;
#endif
#if WIFI_ROLE == 0
    g_spi2_p2.error=SPI2_BUS_ERROR; g_spi2_p2.state=SPI2_FAULT;
#else
    g_transport.error=TRANSPORT_ERROR_BUS; g_transport.state=TRANSPORT_FAULT;
#if WIFI_ROLE == 2
    g_peer_spi2.state=PEER_SPI2_FAULT;
#endif
#endif
}

void WifiFreezeFaultRecords(void)
{
    if (!g_wifi_fault) return;
#if WIFI_ROLE == 0
    if (g_gateway_records.status!=GW_PASS) {
        Records_Fail(990U+g_wifi_fault);
        Records_Freeze();
    }
#else
    PeerService_Abort(900U+g_wifi_fault);
#endif
}

void WifiDispatch(void)
{
#if IP570_PEER_WIRED
    copy_poll();
#endif
    if (g_wifi_fault) { WifiFail(g_wifi_fault); return; }
#if WIFI_ROLE != 2
    if (waiting[BL_UART] && g_gateway_uart_rx==GW_UART_ACTIVE) {
        if (waiting[BL_UART]!=uartLen) { WifiFail(21); return; }
        memcpy(uartRx,inbox(BL_UART),uartLen); waiting[BL_UART]=0; g_gateway_uart_rx=GW_UART_DONE;
    }
#endif
#if WIFI_ROLE == 0
#if WIFI_REFILL_WINDOW
    if (localWrite && g_spi2_p2.state==SPI2_ACTIVE && !tx[BL_P2].size) {
        if (waiting[BL_P2]) { WifiFail(22); return; }
        localWrite=0;
        g_spi2_p2.transferred=g_spi2_p2.length;
        g_spi2_p2.state=SPI2_DONE;
    }
#endif
    if (waiting[BL_P2] && g_spi2_p2.state==SPI2_ACTIVE && !tx[BL_P2].size) {
        if (shortAck) {
            if (waiting[BL_P2]!=1 || inbox(BL_P2)[0]!=0xac) { WifiFail(22); return; }
            memset(p2Rx,0,g_spi2_p2.length);
        } else {
            if (waiting[BL_P2]!=g_spi2_p2.length) { WifiFail(22); return; }
            memcpy(p2Rx,inbox(BL_P2),waiting[BL_P2]);
        }
        waiting[BL_P2]=0;
        g_spi2_p2.transferred=g_spi2_p2.length; g_spi2_p2.state=SPI2_DONE;
    }
#if WIFI_TURN
    /* G only. After a complete cell has passed validation, let the driver
     * consume the completion and queue its successor before arming IDLE.
     * No recursion from Gateway_Poll into WifiDispatch, no work in IRQ. */
    {
        static unsigned handled;
        unsigned completed=g_wifi_sent+g_wifi_received;
        if (completed!=handled) {
            handled=completed;
            if (g_wifi_online && !g_wifi_fault && Gateway_State()>=GW_FLOW_READY &&
                Gateway_State()<=GW_FLOW_MAINTENANCE) (void)Gateway_Poll();
        }
    }
#endif
#else
#if !defined(IP570_DIRECT_LINK) && !IP570_PEER_WIRED
    dispatch_peer();
#endif
#if WIFI_ROLE == 2
    if (g_peer_spi2.state==PEER_SPI2_ARMED && g_peer_spi2.transmitting && !tx[BL_P2].size) {
        if (!published) {
            if (offer(BL_P2,nextReply,g_peer_spi2.expected)) { WifiFail(24); return; }
            published=1;
        } else {
            g_peer_spi2.received=g_peer_spi2.expected;
            g_peer_spi2.state=PEER_SPI2_DONE;
        }
    } else if (waiting[BL_P2] && g_peer_spi2.state==PEER_SPI2_ARMED && !tx[BL_P2].size) {
        unsigned n=waiting[BL_P2];
#if WIFI_REFILL_WINDOW
        memcpy(command,slots[head],n);
        head=(head+1U)%Window;
        waiting[BL_P2]=--depth?lengths[head]:0;
#else
        memcpy(command,inbox(BL_P2),n);
        waiting[BL_P2]=0;
#endif
        if (!command[0]) { WifiFail(25); return; }
#if WIFI_REFILL_WINDOW
        if (!local_write(command,n))
#endif
        {
            if (n==BOOT_BYTES) memcpy(reply,nextReply,n);
            else reply[0]=0xac;
            if (offer(BL_P2,reply,n==BOOT_BYTES?n:1U)) { WifiFail(26); return; }
        }
        g_peer_spi2.received=n; g_peer_spi2.state=PEER_SPI2_DONE;
    }
#endif
#endif
}

#ifndef IP570_DIRECT_LINK
/* Prepare once per actual transaction. Commit only after DMA and the return CRC succeed. */
void WifiPrepare(uint8_t *p)
{
    if (!g_wifi_online) {
        blCell(p,WIFI_ROLE,BL_SYNC,0,NULL,0,0);
#if WIFI_BURST || WIFI_IRQ
        /* Version and mode live in the CRC protected padding of SYNC only. */
        p[10]=BL_VERSION==4?0xb7:BL_VERSION==3?0xb6:BL_VERSION==2?0xb4:0xb3;
#if WIFI_ROLE==0 && WIFI_LATENCY_REPLAY
        p[11]=2;
#else
        p[11]=1;
#endif
        blPut16(p+BL_CELL-2,blCrc(p,BL_CELL-2));
#endif
        return;
    }
#if IP570_PEER_WIRED
    if (copy_phase==CopySeal || copy_phase==CopyExchange) {
        blCell(p,WIFI_ROLE,BL_IDLE,txSeq,NULL,0,0);
        return;
    }
#endif
    if (!sending) for (unsigned k=1;k<=3;++k) if (tx[k].size) { sending=k; break; }
    blCell(p,WIFI_ROLE,sending,txSeq,tx[sending].data,tx[sending].size,sent);
}
#if WIFI_IRQ
/* Only serialize the next piece of the immutable, already authorized frame.
 * No new send, RX consumption, sequence increment or protocol transition. */
int WifiPreviewNext(uint8_t *cell)
{
    if (!g_wifi_online || g_wifi_fault || !sending) return 0;
    unsigned size=tx[sending].size;
    unsigned next=sent+blPart(size,sent);
    if (next>=size) return 0;
    blCell(cell,WIFI_ROLE,sending,(uint16_t)(txSeq+1U),tx[sending].data,size,next);
    return 1;
}
#endif
void WifiComplete(const uint8_t *p)
{
    if (g_wifi_fault) return;
    ++g_wifi_cells;
    if (!g_wifi_online) {
        if (blValid(p,WIFI_ROLE) && p[2]==BL_READY && !bl16(p+4)) {
            g_wifi_online=1;
            awaitingSyncTail=1;
        }
        /* Before the operator selects bridge mode the ESP still runs echo. */
        return;
    }
    if (!blValid(p,WIFI_ROLE)) { WifiFail(31); return; }
    ++txSeq;
    if (sending) {
        sent+=blPart(tx[sending].size,sent);
        if (sent==tx[sending].size) {
#if IP570_PEER_WIRED
            if ((WIFI_ROLE==1 && sending==BL_UART && sent==62 && tx[sending].data[0]==6) ||
                (WIFI_ROLE==2 && sending==BL_P2 && sent==51 && tx[sending].data[0]==0x38)) {
                if (copy_phase || g_transport.state!=TRANSPORT_IDLE) { WifiFail(49); return; }
                copy_start=g_board.systick_ms; copy_lane=sending; copy_phase=CopySeal;
                sending=sent=0;
            } else {
            if (copy_phase==CopyReturn) copy_phase=CopyIdle;
#endif
#if WIFI_ROLE != 2
            if (sending==BL_UART) g_gateway_uart_tx=GW_UART_DONE;
#endif
            tx[sending].size=0; sending=sent=0; ++g_wifi_sent;
#if IP570_PEER_WIRED
            }
#endif
        }
    }
    if (awaitingSyncTail) {
        awaitingSyncTail=0;
        if (p[2]==BL_READY && !bl16(p+4)) return;
    }
    if (p[2]>BL_PEER || bl16(p+4)!=rxSeq) { WifiFail(32); return; }
    ++rxSeq;
    unsigned k=p[2],n=bl16(p+6),off=bl16(p+8);
#if IP570_PEER_WIRED
    if (n==CopyBytes) {
        if (copy_phase!=CopySeal || k!=copy_lane || off || assembling ||
            !copy_valid(p+10,WIFI_ROLE,g_peer_service.row) ||
            g_transport.state!=TRANSPORT_IDLE) { WifiFail(50); return; }
        memcpy(g_spi_tx,p+10,CopyBytes);
        if (Transport_SPI_Arm(CopyBytes,15U)) { WifiFail(51); return; }
        copy_phase=CopyExchange;
        return;
    }
#endif
    if (!k && !assembling) return;
    unsigned busy=waiting[k];
#if WIFI_REFILL_WINDOW && WIFI_ROLE==2
    if (k==BL_P2) busy=depth==Window;
#endif
    if (!k || busy || off!=received || (assembling && (assembling!=k || n!=total))) {
        WifiFail(33); return;
    }
    assembling=k; total=n;
    unsigned count=blPart(n,off);
    memcpy(inbox(k)+off,p+10,count); received+=count;
    if (received==n) {
#if WIFI_REFILL_WINDOW && WIFI_ROLE==2
        if (k==BL_P2) {
            lengths[(head+depth)%Window]=(uint8_t)n;
            ++depth;
            waiting[k]=lengths[head];
        } else
#endif
        waiting[k]=n;
        assembling=received=0; ++g_wifi_received;
    }
}
#endif
