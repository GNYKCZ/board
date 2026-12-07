#include "spi1_m.h"
#include "motor_remote.h"
#include "motor_test.h"
#include "records.h"
#include "gateway.h"
#include "session_wire.h"
#include <string.h>
volatile GmDiagnostics g_gm;
uint16_t g_gm_taken_cs_us;
static uint8_t offered[64], inbox[4][64];
static unsigned produced,consumed,ready;
struct MockBkp { unsigned DR2,DR3; } mock_bkp={1,0};
extern uint32_t host_clock_us;
uint16_t Timebase_Microseconds(void) { return (uint16_t)host_clock_us; }
int GmInit(void) { produced=consumed=ready=0; memset(offered,0,64); g_gm.error=0; return 0; }
void GmStop(void) { ready=0; }
int GmReply(const uint8_t f[64],int r) {
    memcpy(offered,f,64); ready=(unsigned)r;
    return 0;
}
int GmTake(uint8_t f[64]) {
    if(produced==consumed) return 0;
    g_gm_taken_cs_us=Timebase_Microseconds();
    memcpy(f,inbox[(consumed++)%4],64); return 1;
}
unsigned host_m_ready(void) { return ready; }
unsigned host_m_deadline(void) { return MR_COMMAND_DEADLINE_US; }
unsigned host_m_period(void) { return MR_PERIOD_US; }
unsigned host_m_apply(void) { return MR_APPLY_US; }
unsigned host_m_profile(void) { return MR_WIRE_PROFILE; }
unsigned host_boot_bytes(void) { return BOOT_BYTES; }
unsigned host_g_ready(void) { return Gateway_State()==GW_FLOW_READY; }
unsigned host_m_completed(void) { return g_motor_test.completed; }
unsigned host_m_terminal(void) { return g_motor_test.terminal_done; }
unsigned host_g_failed(void) { return g_gateway_records.status==GW_FAIL; }
unsigned host_g_error(void) { return g_gateway_records.first_error; }
unsigned host_m_error(void) { return g_motor_test.error; }
/* Physical CS edges use the reply armed before the falling edge. */
void host_m_cs_begin(uint8_t reply[64]) {
    memcpy(reply,offered,64);
    ready=0;
}
void host_m_cs_end(const uint8_t f[64]) {
    memcpy(inbox[(produced++)%4],f,64);
}
