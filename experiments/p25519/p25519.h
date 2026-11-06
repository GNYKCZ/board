#ifndef EXPERIMENT_P25519_H
#define EXPERIMENT_P25519_H
#include <stdint.h>

typedef struct { uint32_t word[8]; } P255;
typedef struct { uint32_t word[17]; } P255Accumulator;

extern const P255 p255_modulus;
int p255_decode(P255 *out, const uint8_t in[32]);
int p255_candidate(P255 *out, const uint8_t little_endian[32]);
void p255_encode(uint8_t out[32], const P255 *x);
/* Arithmetic requires canonical inputs. Out may alias an input. */
void p255_add(P255 *out, const P255 *a, const P255 *b);
void p255_sub(P255 *out, const P255 *a, const P255 *b);
/* Initialize to zero or one canonical base. Accumulate at most ten products. */
void p255_acc_add(P255Accumulator *acc, const P255 *a, const P255 *b);
void p255_acc_finish(P255 *out, const P255Accumulator *acc);
void p255_scale(P255 *out, const P255 *x);
void p255_unscale(P255 *out, const P255 *x);
int32_t p255_centered_low16(const P255 *x);
#endif
