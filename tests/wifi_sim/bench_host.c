#include "bench_io.h"
#if WIFI_ROLE == 0
#include "gateway.h"
volatile uint32_t g_gateway_ms;
uint32_t host_clock_us;
int GatewayBoard_Init(void) { return 0; }
void USART1Debug_Poll(void) {}
int host_poll(unsigned now) { host_clock_us=now; g_gateway_ms=now/1000U; return Gateway_Poll(); }
#else
#include "board.h"
#include "board_transport.h"
#include "peer_service.h"
#include "peer_export.h"
volatile BoardDiagnostics g_board;
uint8_t g_spi_rx[BOARD_SPI_BUFFER_SIZE],g_spi_tx[BOARD_SPI_BUFFER_SIZE];
uint8_t g_client_rx[sizeof(g_client_rx)],g_client_tx[sizeof(g_client_tx)];
static uint32_t clock_us;
void PeerExport_Init(void) {}
void PeerExport_Poll(void) {}
uint16_t PeerBoard_Microseconds(void) { return (uint16_t)clock_us; }
void host_init(void) { Transport_Init(); PeerService_Init(); }
int host_poll(unsigned now) { clock_us=now; g_board.systick_ms=now/1000U; return PeerService_Poll(); }
unsigned host_peer_error(void) { return g_peer_service.failure; }
#endif
