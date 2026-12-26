/* Last modified: 2026-11-07 15:27:04 UTC+8. */
#include "session_wire.h"
#include "p1_link.h"
#include "../../Common/ip570_schedule.h"
#include <string.h>

#if LIVE52_COMPACT
#define BOOT_WIRE_VERSION 9U
#elif defined(THREE_BOARD_IP570_STATE3) && THREE_BOARD_IP570_STATE3
#define BOOT_WIRE_VERSION (6U + IP570_SCHEDULE_REPLAY + IP570_SCHEDULE_B)
#elif THREE_BOARD_IP570_DRIVE
#define BOOT_WIRE_VERSION 3U
#else
#define BOOT_WIRE_VERSION 2U
#endif

static void put64(uint8_t *out, uint64_t value)
{
    unsigned i;
    for (i = 8U; i > 0U; --i) { out[i - 1U] = (uint8_t)value; value >>= 8; }
}
static int matches_step(const uint8_t *data, uint64_t expected)
{
    uint8_t step[8];
    put64(step, expected);
    return memcmp(step, data, sizeof(step)) == 0;
}
void boot_encode(uint8_t out[BOOT_BYTES], unsigned response, const BootFrame *frame,
                 const uint8_t fingerprint[32])
{
    unsigned i;
    memset(out,0,BOOT_BYTES);
    out[0]=(uint8_t)(response?BOOT_RESPONSE:BOOT_REQUEST); out[1]=BOOT_WIRE_VERSION;
    out[2]=(uint8_t)frame->command; out[3]=(uint8_t)frame->role;
    for (i=0U;i<4U;++i) { out[4U+i]=(uint8_t)(frame->sequence>>(24U-8U*i)); }
    put64(out+8U,frame->epoch); memcpy(out+16U,fingerprint,16U);
    out[32]=(uint8_t)frame->state; out[33]=(uint8_t)frame->error;
    (void)client_uart_seal(out,BOOT_BYTES);
}
int boot_decode(BootFrame *frame,const uint8_t *data,size_t length,unsigned response,
                unsigned role,const uint8_t fingerprint[32])
{
    unsigned i;
    if (length!=BOOT_BYTES || client_uart_check(data,length)!=0 ||
        data[0]!=(response?BOOT_RESPONSE:BOOT_REQUEST) || data[1]!=BOOT_WIRE_VERSION ||
        data[2]<BOOT_CONNECT || data[2]>BOOT_STATUS || data[3]!=role ||
        memcmp(data+16U,fingerprint,16U)!=0 || data[32]>BOOT_CONTROL_READY) { return -1; }
    for (i=34U;i<BOOT_BYTES-2U;++i) { if (data[i]) { return -1; } }
    frame->command=data[2]; frame->role=role; frame->sequence=0U; frame->epoch=0U;
    for (i=4U;i<8U;++i) { frame->sequence=(frame->sequence<<8)|data[i]; }
    for (i=8U;i<16U;++i) { frame->epoch=(frame->epoch<<8)|data[i]; }
    frame->state=data[32]; frame->error=data[33];
    return 0;
}
int session_wire_hello(uint8_t *out, size_t capacity, WireRole peer, const uint8_t binding[32],
                        uint64_t first, const uint8_t fingerprint[32])
{
    if (out == NULL || fingerprint == NULL || binding == NULL) { return -1; }
    if (peer == WIRE_P2) {
        return wire_p2_compact_encode(out, capacity, binding, GW_BOOT_HELLO, first, fingerprint, 32U);
    }
    if (peer != WIRE_P1 || capacity < CLIENT_UART_INPUT_BYTES) { return -1; }
    memset(out, 0, CLIENT_UART_INPUT_BYTES);
    out[0] = GW_BOOT_HELLO;
    put64(out + 1U, first);
    memcpy(out + 9U, fingerprint, 32U);
    return client_uart_seal(out, CLIENT_UART_INPUT_BYTES);
}
int session_wire_ack(const uint8_t *data, size_t length, WireRole peer, const uint8_t binding[32],
                      uint64_t first, const uint8_t fingerprint[32])
{
    WireFrame frame;
    if (data == NULL || fingerprint == NULL || binding == NULL) { return -1; }
    if (peer == WIRE_P2) {
        return length == GW_P2_BOOT_BYTES && wire_p2_compact_decode(&frame, data, length, binding) == 0 &&
               frame.tag == GW_BOOT_ACK && frame.step == first && frame.body_length == 32U &&
               memcmp(frame.body, fingerprint, 32U) == 0 ? 0 : -1;
    }
    return peer == WIRE_P1 && length == CLIENT_UART_RESULT_BYTES &&
           client_uart_check(data, length) == 0 && data[0] == GW_BOOT_ACK &&
           matches_step(data + 1U, first) && memcmp(data + 9U, fingerprint, 16U) == 0 ? 0 : -1;
}
int session_wire_terminal(uint8_t out[BOOT_BYTES], uint64_t last, const uint8_t manifest[32],
                           unsigned passed, unsigned count, uint32_t error)
{
    unsigned i;
    if (out == NULL || manifest == NULL || passed > 1U || count > 65535U) { return -1; }
    memset(out, 0, BOOT_BYTES);
    out[0] = GW_TERMINAL; put64(out + 1U, last);
    memcpy(out + 9U, manifest, 16U);
    out[25] = (uint8_t)passed;
    out[26] = (uint8_t)(count >> 8); out[27] = (uint8_t)count;
    for (i = 0U; i < 4U; ++i) { out[28U + i] = (uint8_t)(error >> (24U - 8U * i)); }
    return client_uart_seal(out, BOOT_BYTES);
}
int session_wire_ready(const uint8_t data[27], uint64_t first, const uint8_t fingerprint[32])
{
    return data != NULL && client_uart_check(data, 27U) == 0 && data[0] == GW_BOOT_READY &&
           matches_step(data + 1U, first) && memcmp(data + 9U, fingerprint, 16U) == 0 ? 0 : -1;
}
int session_wire_terminal_ack(const uint8_t data[27], uint64_t last, const uint8_t manifest[32])
{
    return client_uart_check(data, 27U) == 0 && data[0] == GW_TERMINAL_ACK &&
           matches_step(data + 1U, last) && memcmp(data + 9U, manifest, 16U) == 0 ? 0 : -1;
}
