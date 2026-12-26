#ifndef IP570_BENCH_LINK_H
#define IP570_BENCH_LINK_H
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#ifdef WIFI_ROLE
#include "wire.h"
#endif

/* One fixed, full-duplex DMA cell. All multibyte fields here are little endian.
 * Radio carries complete messages. Only one fragmented message per SPI direction. */
enum { BL_IDLE, BL_UART, BL_P2, BL_PEER, BL_SYNC, BL_READY, BL_FAULT };
#if WIFI_IRQ
#if defined(WIFI_ROLE) && (!WIFI_COMPACT || !WIFI_PIPELINE || !IP570_SCHEDULE_REPLAY || !WIFI_REPLAY_WIZARD)
#error IRQ requires the motor-disabled Compact replay
#endif
#ifndef WIFI_CELL_BYTES
#define WIFI_CELL_BYTES 128
#endif
#if WIFI_CELL_BYTES != 128 && !defined(BOARDWIFI_RADIO_MODEL) && !defined(WIFI_MODEL) && !defined(WIFI_IRQ_SWEEP)
#error IRQ firmware v4 requires 128-byte cells
#endif
#if IP570_PEER_WIRED
enum { BL_CELL=WIFI_CELL_BYTES, BL_VERSION=4 };
#else
enum { BL_CELL=WIFI_CELL_BYTES, BL_VERSION=2 };
#endif
#else
enum { BL_CELL=64, BL_VERSION=1 };
#endif
enum { BL_PART=BL_CELL-12, BL_MAX=747, BL_SMALL=128 };
typedef struct { uint16_t size; uint8_t kind, data[BL_MAX]; } BLMessage;
static inline unsigned bl16(const uint8_t *p) { return p[0] | ((unsigned)p[1]<<8); }
static inline void blPut16(uint8_t *p,unsigned v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static inline uint32_t bl32(const uint8_t *p) { return bl16(p) | ((uint32_t)bl16(p+2)<<16); }
static inline void blPut32(uint8_t *p,uint32_t v) { blPut16(p,v); blPut16(p+2,v>>16); }
static inline unsigned blOther(unsigned role,unsigned kind)
{
    if (kind==BL_UART && role<=1) return 1-role;
    if (kind==BL_P2 && (role==0 || role==2)) return 2-role;
    if (kind==BL_PEER && (role==1 || role==2)) return 3-role;
    return 255;
}
static inline uint16_t blCrc(const uint8_t *p,unsigned n)
{
#ifdef WIFI_ROLE
    /* The STM32 business firmware already links the CCITT-FALSE table. */
    return wire_crc16_ccitt_false(p,n);
#else
    uint16_t c=0xffff;
    while (n--) {
        unsigned x=(c>>8)^*p++;
        x^=x>>4;
        c=(uint16_t)((c<<8)^(x<<12)^(x<<5)^x);
    }
    return c;
#endif
}
static inline unsigned blPart(unsigned n,unsigned offset)
{ return n-offset>BL_PART ? (unsigned)BL_PART : n-offset; }
static inline void blCell(uint8_t *p,unsigned role,unsigned kind,unsigned seq,
                          const uint8_t *data,unsigned size,unsigned offset)
{
    unsigned count = size ? blPart(size,offset) : 0;
    p[0]=0xb7; p[1]=(uint8_t)role; p[2]=(uint8_t)kind; p[3]=BL_VERSION;
    blPut16(p+4,seq); blPut16(p+6,size); blPut16(p+8,offset);
    if (count) memcpy(p+10,data+offset,count);
    if (count<BL_PART) memset(p+10+count,0,BL_PART-count);
    blPut16(p+BL_CELL-2,blCrc(p,BL_CELL-2));
}
static inline int blValid(const uint8_t *p,unsigned role)
{
    unsigned n=bl16(p+6), off=bl16(p+8);
    if (p[0]!=0xb7 || p[1]!=role || p[3]!=BL_VERSION || bl16(p+BL_CELL-2)!=blCrc(p,BL_CELL-2)) return 0;
#if IP570_PEER_WIRED
    if (p[2]==BL_PEER) return 0;
#endif
    if (p[2]==BL_IDLE || (p[2]>=BL_SYNC && p[2]<=BL_FAULT)) return !n && !off;
    return blOther(role,p[2])<3 && n && n<=(p[2]==BL_PEER ? BL_MAX : BL_SMALL) && off<n;
}
#endif
