#include "spi1_m.h"
#include <string.h>
volatile GmDiagnostics g_gm;
static uint8_t offered[64], inbox[4][64];
static uint8_t armed_reply[64];
static unsigned produced,consumed,ready;
struct MockBkp { unsigned DR2,DR3; } mock_bkp={1,0};
extern volatile uint32_t g_gateway_ms;
uint16_t Timebase_Microseconds(void) { return (uint16_t)(g_gateway_ms*1000U); }
int GmInit(void) { produced=consumed=ready=0; memset(offered,0,64); memset(armed_reply,0,64); g_gm.error=0; return 0; }
void GmStop(void) { ready=0; }
int GmReply(const uint8_t f[64],int r) {
    memcpy(offered,f,64); ready=(unsigned)r;
    if (r) { memcpy(armed_reply,f,64); }
    return 0;
}
int GmTake(uint8_t f[64]) {
    if(produced==consumed) return 0;
    memcpy(f,inbox[(consumed++)%4],64); return 1;
}
unsigned host_m_ready(void) { return ready; }
void host_m_transfer(const uint8_t f[64],uint8_t reply[64]) {
    memcpy(reply,offered,64);
    memcpy(inbox[(produced++)%4],f,64); ready=0;
}
/* Physical CS edges use the reply armed before the falling edge. */
void host_m_cs_begin(uint8_t reply[64]) {
    memcpy(reply,armed_reply,64);
    ready=0;
}
void host_m_cs_end(const uint8_t f[64]) {
    memcpy(inbox[(produced++)%4],f,64);
    memcpy(armed_reply,offered,64);
}
