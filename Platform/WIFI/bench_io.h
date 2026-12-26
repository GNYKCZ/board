#ifndef WIFI_BENCH_IO_H
#define WIFI_BENCH_IO_H
#include <stdint.h>
#if !defined(WIFI_ROLE) || WIFI_ROLE<0 || WIFI_ROLE>2
#error Define WIFI_ROLE as G=0, P1=1 or P2=2
#endif
extern volatile unsigned g_wifi_fault,g_wifi_online,g_wifi_cells,g_wifi_sent,g_wifi_received;
void WifiFail(unsigned why);
void WifiDispatch(void);
void WifiPrepare(uint8_t *cell);
#if WIFI_IRQ
int WifiPreviewNext(uint8_t *cell);
#endif
void WifiComplete(const uint8_t *cell);
void WifiFreezeFaultRecords(void);
#endif
