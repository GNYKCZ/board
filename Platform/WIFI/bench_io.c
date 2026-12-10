/* Live52 transport adapter for the separate WifiBench target. Single main-loop owner. */
#include "../../ESP32/BenchLink.h"
#include "usart2_p1.h"
#include "session_wire.h"
#if WIFI_ROLE == 0
#include "spi2_p2.h"
#else
#include "board_transport.h"
#include "peer_spi2.h"
#endif
#include "bench_io.h"

volatile unsigned g_wifi_fault, g_wifi_online, g_wifi_cells, g_wifi_sent, g_wifi_received;
typedef struct { const uint8_t *data; unsigned size; } Pending;
static Pending tx[4];
static unsigned sending, sent, assembling, received, total, waiting[4];
static uint16_t txSeq,rxSeq;
static uint8_t small[BL_SMALL];
#if WIFI_ROLE != 0
static uint8_t large[BL_MAX], dummy[3];
#endif
static uint8_t *storage(unsigned kind)
{
#if WIFI_ROLE != 0
    if (kind==BL_PEER) return large;
#else
    (void)kind;
#endif
    return small;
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
    p2Rx=rx; g_spi2_p2.length=n; g_spi2_p2.transferred=0;
    g_spi2_p2.started=now; g_spi2_p2.budget=budget; g_spi2_p2.state=SPI2_ACTIVE;
    return 0;
}
void SPI2P2_Poll(uint32_t now)
{
    if (g_spi2_p2.state==SPI2_ACTIVE && now-g_spi2_p2.started>=g_spi2_p2.budget) WifiFail(14);
}
void SPI2P2_RxIRQ(void) { WifiFail(15); }
void SPI2P2_TxIRQ(void) { WifiFail(15); }
void SPI2P2_ErrorIRQ(void) { WifiFail(15); }
void SPI2P2_ReadyIRQ(void) { WifiFail(15); }
#else
volatile TransportLane g_transport[TRANSPORT_LANES];
void Transport_Init(void) { memset((void*)g_transport,0,sizeof(g_transport)); }
void Transport_Stop(void)
{
    if (tx[BL_PEER].size) WifiFail(16);
    g_transport[0].state=TRANSPORT_IDLE;
}
int Transport_Quiescent(void) { return g_transport[0].state!=TRANSPORT_ARMED; }
void Transport_Poll(void)
{
    if (g_transport[0].state==TRANSPORT_ARMED &&
        g_board.systick_ms-g_transport[0].started_ms>=g_transport[0].timeout_ms) WifiFail(17);
}
int Transport_SPI_Arm(uint16_t n,uint32_t timeout)
{
    if (g_transport[0].state!=TRANSPORT_IDLE || n<3 || n>sizeof(g_spi_tx)) return -1;
    if (!g_spi_tx[0]) {
        unsigned i;
        for (i=0;i<n-2U;++i) if (g_spi_tx[i]) return -1;
        uint16_t crc=blCrc(g_spi_tx,n-2U);
        if (g_spi_tx[n-2U]!=(crc>>8) || g_spi_tx[n-1U]!=(uint8_t)crc) return -1;
        dummy[0]=0; blPut16(dummy+1,n);
        if (offer(BL_PEER,dummy,sizeof(dummy))) return -1;
    } else if (offer(BL_PEER,g_spi_tx,n)) return -1;
    g_transport[0].expected=n; g_transport[0].started_ms=g_board.systick_ms;
    g_transport[0].timeout_ms=timeout; g_transport[0].state=TRANSPORT_ARMED;
    return 0;
}
int Transport_Release(unsigned lane)
{
    if (lane || g_transport[0].state!=TRANSPORT_DONE) return -1;
    g_transport[0].state=TRANSPORT_IDLE; return 0;
}
void Transport_DMA_IRQHandler(unsigned channel) { (void)channel; WifiFail(18); }
void Transport_SPI_IRQHandler(void) { WifiFail(18); }
void Transport_CS_IRQHandler(void) { WifiFail(18); }
void Transport_Ready_IRQHandler(void) { WifiFail(18); }
#endif

#if WIFI_ROLE == 2
volatile PeerSpi2Diagnostics g_peer_spi2;
static uint8_t reply[BL_SMALL], command[BL_SMALL], nextReply[BL_SMALL];
static unsigned published;
void PeerSPI2_Stop(void) { g_peer_spi2.state=PEER_SPI2_IDLE; }
int PeerSPI2_Init(void) { PeerSPI2_Stop(); return g_wifi_fault?-1:0; }
int PeerSPI2_Listen(const uint8_t p[BOOT_BYTES])
{
    if (g_peer_spi2.state!=PEER_SPI2_IDLE || g_wifi_fault) return -1;
    memset(nextReply,0,sizeof(nextReply));
    if (p) memcpy(nextReply,p,BOOT_BYTES);
    g_peer_spi2.transmitting=0; g_peer_spi2.state=PEER_SPI2_ARMED; return 0;
}
int PeerSPI2_Receive(void) { return PeerSPI2_Listen(NULL); }
int PeerSPI2_Send(const uint8_t *p,size_t n)
{
    if (!p || !n || n>BL_SMALL || PeerSPI2_Receive()) return -1;
    memcpy(nextReply,p,n); published=0; g_peer_spi2.expected=n; g_peer_spi2.transmitting=1; return 0;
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
    g_transport[0].error=TRANSPORT_ERROR_BUS; g_transport[0].state=TRANSPORT_FAULT;
#if WIFI_ROLE == 2
    g_peer_spi2.state=PEER_SPI2_FAULT;
#endif
#endif
}

void WifiDispatch(void)
{
    if (g_wifi_fault) { WifiFail(g_wifi_fault); return; }
#if WIFI_ROLE != 2
    if (waiting[BL_UART] && g_gateway_uart_rx==GW_UART_ACTIVE) {
        if (waiting[BL_UART]!=uartLen) { WifiFail(21); return; }
        memcpy(uartRx,inbox(BL_UART),uartLen); waiting[BL_UART]=0; g_gateway_uart_rx=GW_UART_DONE;
    }
#endif
#if WIFI_ROLE == 0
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
#else
    if (waiting[BL_PEER] && g_transport[0].state==TRANSPORT_ARMED && !tx[BL_PEER].size) {
        unsigned n=g_transport[0].expected;
        if (!large[0] && waiting[BL_PEER]==3 && bl16(large+1)==n) {
            memset(g_spi_rx,0,n);
            uint16_t crc=blCrc(g_spi_rx,n-2U);
            g_spi_rx[n-2U]=(uint8_t)(crc>>8); g_spi_rx[n-1U]=(uint8_t)crc;
        } else if (waiting[BL_PEER]==n && large[0]) memcpy(g_spi_rx,large,n);
        else { WifiFail(23); return; }
        waiting[BL_PEER]=0; g_transport[0].transferred=n; g_transport[0].state=TRANSPORT_DONE;
    }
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
        memcpy(command,inbox(BL_P2),n);
        if (!command[0]) { WifiFail(25); return; }
        if (n==BOOT_BYTES) memcpy(reply,nextReply,n);
        else reply[0]=0xac;
        if (offer(BL_P2,reply,n==BOOT_BYTES?n:1U)) { WifiFail(26); return; }
        waiting[BL_P2]=0; g_peer_spi2.received=n; g_peer_spi2.state=PEER_SPI2_DONE;
    }
#endif
#endif
}

/* Prepare once per actual transaction. Commit only after DMA and the return CRC succeed. */
void WifiPrepare(uint8_t *p)
{
    if (!g_wifi_online) { blCell(p,WIFI_ROLE,BL_SYNC,0,NULL,0,0); return; }
    if (!sending) for (unsigned k=1;k<=3;++k) if (tx[k].size) { sending=k; break; }
    blCell(p,WIFI_ROLE,sending,txSeq,tx[sending].data,tx[sending].size,sent);
}
void WifiComplete(const uint8_t *p)
{
    if (g_wifi_fault) return;
    ++g_wifi_cells;
    if (!g_wifi_online) {
        if (blValid(p,WIFI_ROLE) && p[2]==BL_READY) g_wifi_online=1;
        /* Before the operator selects bridge mode the ESP still runs echo. */
        return;
    }
    if (!blValid(p,WIFI_ROLE)) { WifiFail(31); return; }
    ++txSeq;
    if (sending) {
        sent+=blPart(tx[sending].size,sent);
        if (sent==tx[sending].size) {
#if WIFI_ROLE != 2
            if (sending==BL_UART) g_gateway_uart_tx=GW_UART_DONE;
#endif
            tx[sending].size=0; sending=sent=0; ++g_wifi_sent;
        }
    }
    if (p[2]==BL_READY && !rxSeq) return; /* Last pipelined SYNC response. */
    if (p[2]>BL_PEER || bl16(p+4)!=rxSeq) { WifiFail(32); return; }
    ++rxSeq;
    unsigned k=p[2],n=bl16(p+6),off=bl16(p+8);
    if (!k && !assembling) return;
    if (!k || waiting[k] || off!=received || (assembling && (assembling!=k || n!=total))) {
        WifiFail(33); return;
    }
    assembling=k; total=n;
    unsigned count=blPart(n,off);
    memcpy(inbox(k)+off,p+10,count); received+=count;
    if (received==n) { waiting[k]=n; assembling=received=0; ++g_wifi_received; }
}
