#ifndef SECURE_CONTROL_TRUNCATION_PROFILE_H
#define SECURE_CONTROL_TRUNCATION_PROFILE_H
/* Protocol 2: floor(log2(2^255-19)) - lambda - 1 = 125. */
#define SC_TRUNC_ELL 16U
#define SC_TRUNC_LAMBDA 128U
#define SC_TRUNC_KAPPA 125U
#define SC_TRUNC_R_BITS 237U
#define SC_TRUNC_R_BYTES 30U
#define SC_TRUNC_RP_BYTES 2U
#define SC_TRUNC_MASK_STRIDE 32U
/* Four slots keep three- and four-state owners on the same layout. */
#define SC_TRUNC_MASK_BYTES 128U
#define SC_TRUNC_MASK_BLOCKS 2U
#define SC_TRUNC_PROFILE "sc-p25519-chacha20-k125-l128-r237-v2"
#if SC_TRUNC_KAPPA != 254U - SC_TRUNC_LAMBDA - 1U || SC_TRUNC_R_BITS != SC_TRUNC_KAPPA - SC_TRUNC_ELL + SC_TRUNC_LAMBDA
#error Inconsistent Protocol 2 truncation profile
#endif
#endif
