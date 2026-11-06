#include "p25519.h"

/* Proposed P2 storage, not a replacement for the production runtime. */
typedef struct {
    P255 correction[13];
    uint8_t phase, bitmap;
} CorrectionSlot;

typedef struct {
    P255 matrix[30], state[4], output;
    uint8_t spi_tx[1100], spi_rx[1100];
    P255 materials[36];
    union {
        struct { P255 prefix[34], base[5], suffix[10], input_mask[2]; } matrix;
        struct { P255 masks[8], base[4], masked[4], pending[4]; } truncation;
    } work;
    CorrectionSlot pool[4];
    /* One aligned link workspace budget for SPI2 frames and owner metadata. */
    uint8_t gateway_workspace[512];
    /* 128 B header plus 24 rows, each retaining all five local shares. */
    uint8_t records[128+24*176];
} P255P2Layout;

/* P2 map: 15864 B minus 8785 B of replaced objects, plus 100 B reserve.
   The resulting 7179 B includes the existing 4096 B stack. */
typedef char layout_fits[(sizeof(P255P2Layout)+7179U<=20480U)?1:-1];
unsigned p255_p2_layout_bytes(void) { return sizeof(P255P2Layout); }
