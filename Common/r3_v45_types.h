#ifndef R3_V45_TYPES_H
#define R3_V45_TYPES_H

#include <stddef.h>
#include <stdint.h>
#include "field.h"
#include "wire_identity.h"

/* Research 3 v4.5 inverted pendulum dimensions:
 * (n_o, n_u, n_m) = (2, 1, 2), n_x = 3, n_s = 5, n_r = 3, n_r_aug = 4. */
#define R3_NO            2U
#define R3_NU            1U
#define R3_NM            2U
#define R3_NX            (R3_NO + R3_NU)
#define R3_NS            (R3_NX + R3_NM)
#define R3_NR            (R3_NO + R3_NU)
#define R3_NR_AUG        (R3_NO + 2U * R3_NU)
#define R3_MAT_ELEMS     (R3_NR_AUG * R3_NS)
#define R3_OBS_MAT_ELEMS (R3_NO * R3_NS)
#define R3_STEPS_DEFAULT 4096U

/* Background prep vector Y_k^prep (G -> P2):
 * non-final step: Gamma_V[5] + Z[4] + Gamma_Z_obs[2] + Gamma_H[2] + ell[2] + Gamma_ell[2] = 17
 * final step k=N: Gamma_V[5] + Z[4] + Gamma_Z_obs[2] = 11 */
#define R3_PREP_FINAL_ELEMS   (R3_NS + R3_NR_AUG + R3_NO)
#define R3_PREP_FULL_ELEMS    (R3_PREP_FINAL_ELEMS + 3U * R3_NO)
#define R3_PREP_OFF_GAMMA_V   0U
#define R3_PREP_OFF_Z         5U
#define R3_PREP_OFF_GAMMA_Z   9U
#define R3_PREP_OFF_GAMMA_H   11U
#define R3_PREP_OFF_ELL       13U
#define R3_PREP_OFF_GAMMA_ELL 15U

/* Wire framing: strictly <= 140 B per frame across all links. */
#define R3_FRAME_HDR_BYTES    8U
#define R3_FRAME_CRC_BYTES    2U
#define R3_MAX_FRAG_ELEMS     4U
#define R3_MAX_PAYLOAD_BYTES  (R3_MAX_FRAG_ELEMS * FIELD_BYTES)
#define R3_MAX_FRAME_BYTES    (R3_FRAME_HDR_BYTES + R3_MAX_PAYLOAD_BYTES + R3_FRAME_CRC_BYTES)
#define R3_SPI_BUF_BYTES      140U

typedef char r3_assert_frame_fits_spi[R3_MAX_FRAME_BYTES <= R3_SPI_BUF_BYTES ? 1 : -1];
typedef char r3_assert_mat_elems[R3_MAT_ELEMS == 20U ? 1 : -1];
typedef char r3_assert_prep_full[R3_PREP_FULL_ELEMS == 17U ? 1 : -1];
typedef char r3_assert_prep_final[R3_PREP_FINAL_ELEMS == 11U ? 1 : -1];

enum R3MsgTag {
    R3_MSG_ABORT          = 0xE0,
    R3_MSG_DONE           = 0xE1,
    R3_MSG_S0_GAMMA_U2    = 0xC0,
    R3_MSG_S0_E_SHARE     = 0xC1,
    R3_MSG_S0_SIGMA0      = 0xC2,
    R3_MSG_S05_INIT       = 0xC3,
    R3_MSG_S05_WARM_STATE = 0xC4,
    R3_MSG_PREP           = 0xC5,
    R3_MSG_R1_FOBS        = 0xD1,
    R3_MSG_R2_SIGMAF      = 0xD2,
    R3_MSG_R3_FM          = 0xD3,
    R3_MSG_R4_O           = 0xD4,
    R3_MSG_R5_VERIFY      = 0xD5,
    R3_MSG_R6_P1          = 0xD6,
    R3_MSG_R6_P2_FB       = 0xD7,
    R3_MSG_R6_P2_FA       = 0xD8
};

#define R3_FLAG_ABORT        0x01U
#define R3_FLAG_MISSING_PEER 0x02U
#define R3_FLAG_WARM_START   0x04U
#define R3_FLAG_FINAL_STEP   0x08U

enum R3StreamDomain {
    R3_DOM_STAGE0    = 0x00,
    R3_DOM_WARM_INIT = 0x01,
    R3_DOM_STEP      = 0x02,
    R3_DOM_ELL_MASK  = 0x03,
    R3_DOM_STEP_FB   = 0x04
};

enum R3Error {
    R3_OK = 0,
    R3_ERR_ARG = -1,
    R3_ERR_CRC = -2,
    R3_ERR_TAG = -3,
    R3_ERR_STEP = -4,
    R3_ERR_FRAG = -5,
    R3_ERR_CANON = -6,
    R3_ERR_MISSING_PEER = -7,
    R3_ERR_GATE0 = -8,
    R3_ERR_GATE1 = -9,
    R3_ERR_GATE2_MAC = -10,
    R3_ERR_GATE2_ALPHA = -11,
    R3_ERR_RANGE = -12,
    R3_ERR_ABORTED = -13,
    R3_ERR_ORDER = -14,
    R3_ERR_STREAM = -15
};

typedef struct {
    uint8_t tag;
    uint8_t flags;
    uint16_t step;
    uint8_t frag_idx;
    uint8_t frag_total;
    uint16_t payload_len;
    const uint8_t *payload;
} R3Frame;

typedef struct {
    uint32_t w[4];
} R3Int128;

typedef struct {
    uint8_t key[32];
    uint8_t nonce[12];
    uint8_t block[64];
    uint32_t counter;
    uint8_t used;
    uint8_t failed;
} R3Stream;

enum R3PeerPhase {
    R3_PEER_UNINIT = 0,
    R3_PEER_S0_WAIT_GAMMA_U2,
    R3_PEER_S0_EXCHANGE_E,
    R3_PEER_S0_SEND_SIGMA0,
    R3_PEER_S05_WAIT_INIT,
    R3_PEER_R1_EXCHANGE_F,
    R3_PEER_R2_SEND_SIGMAF,
    R3_PEER_R3_WAIT_FM,
    R3_PEER_R4_EXCHANGE_O,
    R3_PEER_R5_SEND_VERIFY,
    R3_PEER_R6_WAIT_FB,
    R3_PEER_DONE,
    R3_PEER_ABORTED
};

typedef struct {
    FieldElement delta_i;
    FieldElement E[R3_MAT_ELEMS];
    FieldElement A_i[R3_MAT_ELEMS];
    FieldElement B_i[R3_OBS_MAT_ELEMS];

    FieldElement x_obs[R3_NO];
    FieldElement gamma_x_obs[R3_NO];

    FieldElement f_x[R3_NX];
    FieldElement y_work[R3_NR_AUG];
    FieldElement gamma_y_work[R3_NO];
    FieldElement v_i[R3_NS];
    FieldElement scratch[R3_NO];
    int32_t rem[R3_NO];

#if !defined(BOARD_ROLE_P1) || !BOARD_ROLE_P1
    FieldElement prep[R3_PREP_FULL_ELEMS];
    FieldElement fb_d2[R3_NO];
    FieldElement fb_gd2[R3_NO];
#endif

    uint8_t key[32];
    const FieldElement *m_share_rom;
    const FieldElement *gm_share_rom;
    R3Stream stream;

    uint16_t step;
    uint16_t total_steps;
    uint8_t party;
    uint8_t phase;
    uint8_t frag_cursor;
    uint8_t peer_missing;
    uint8_t warm_start;
    uint8_t got_s05_init;
    uint8_t got_s05_warm;
    uint8_t got_r6_fb;
    uint8_t got_r6_fa;
    uint8_t prep_frags_mask;
    int8_t last_error;
    uint32_t tx_bytes;
    uint32_t rx_bytes;
} R3PeerState;

enum R3GwPhase {
    R3_GW_UNINIT = 0,
    R3_GW_S0_SEND_GAMMA_U2,
    R3_GW_S0_RECV_SIGMA0,
    R3_GW_S05_SEND_INIT,
    R3_GW_R2_RECV_SIGMAF,
    R3_GW_R3_SEND_FM,
    R3_GW_R5_RECV_VERIFY,
    R3_GW_R6_SEND_FB,
    R3_GW_DONE,
    R3_GW_ABORTED
};

typedef struct {
    FieldElement delta;
    FieldElement alpha;
    FieldElement u_tilde[R3_MAT_ELEMS];
    uint8_t key_p1[32];
    uint8_t key_p2[32];
    uint8_t key_mask[32];
    int32_t L_q30[R3_NO][R3_NU];

    FieldElement v_total[R3_NS];
    FieldElement next_v_total[R3_NS];
    FieldElement prep_p2[R3_PREP_FULL_ELEMS];
    FieldElement f_a_next;
    FieldElement fb_d2[R3_NO];
    FieldElement fb_gd2[R3_NO];
    FieldElement warm_x2[R3_NO];
    FieldElement warm_gx2[R3_NO];

    FieldElement ver_sigma[4];
    FieldElement ver_u;
    FieldElement ver_t;

    R3Stream stream;

    int64_t last_u_q32;
    int64_t last_a_q32;
    int32_t last_d_q16[R3_NO];
    int32_t last_a_q16;

    uint16_t step;
    uint16_t total_steps;
    uint16_t precomputed_step;
    uint8_t phase;
    uint8_t warm_start;
    uint8_t s0_frags_verified;
    int8_t last_error;
    uint32_t delivered_commands;
    uint32_t tx_bytes;
    uint32_t rx_bytes;
} R3GatewayState;

void r3_i128_zero(R3Int128 *out);
void r3_i128_from_i64(R3Int128 *out, int64_t v);
void r3_i128_neg(R3Int128 *x);
void r3_i128_add(R3Int128 *acc, const R3Int128 *rhs);
void r3_i128_sub(R3Int128 *acc, const R3Int128 *rhs);
void r3_i128_mul_add_i32_i64(R3Int128 *acc, int32_t a, int64_t b);
void r3_i128_mul_sub_i32_i64(R3Int128 *acc, int32_t a, int64_t b);
int  r3_i128_rr_pow2(const R3Int128 *x, unsigned shift, int64_t *out);
int  r3_compute_feedback_q16(int32_t d_out[R3_NO], const int32_t L_q30[R3_NO][R3_NU],
                             const int64_t a_q32[R3_NU], const int64_t u_q32[R3_NU]);
int  r3_round_q32_to_q16(int64_t a_q32, int32_t *out_q16);

int  r3_stream_init(R3Stream *s, const uint8_t key[32], uint8_t domain, uint8_t party, uint64_t step);
int  r3_stream_read(R3Stream *s, uint8_t *out, size_t len);
int  r3_stream_field(R3Stream *s, FieldElement *out);
int  r3_stream_h237(R3Stream *s, FieldElement *out);
int  r3_stream_i16_centered(R3Stream *s, int32_t *out);

int  r3_frame_encode(uint8_t *out, size_t cap, size_t *out_len,
                     uint8_t tag, uint8_t flags, uint16_t step,
                     uint8_t frag_idx, uint8_t frag_total,
                     const FieldElement *elems, size_t elem_count);
int  r3_frame_decode(R3Frame *hdr, FieldElement *elems, size_t max_elems,
                     size_t *out_count, const uint8_t *data, size_t len);
int32_t r3_rem_from_opened(const FieldElement *opened);
int  r3_field_is_zero(const FieldElement *x);

int r3_peer_init(R3PeerState *st, uint8_t party, uint16_t total_steps,
                 const FieldElement *delta_i, const uint8_t key[32],
                 const FieldElement *m_share_rom, const FieldElement *gm_share_rom);
int r3_peer_s0_recv_gamma_u2(R3PeerState *st, const uint8_t *frame, size_t len);
int r3_peer_s0_build_e_frag(R3PeerState *st, uint8_t frag_idx, uint8_t *out, size_t cap, size_t *out_len);
int r3_peer_s0_recv_e_frag(R3PeerState *st, const uint8_t *frame, size_t len, int peer_present);
int r3_peer_s0_build_sigma0_frag(R3PeerState *st, uint8_t frag_idx, uint8_t *out, size_t cap, size_t *out_len);
int r3_peer_s05_recv(R3PeerState *st, const uint8_t *frame, size_t len);

int r3_peer_r1_build_fobs(R3PeerState *st, uint8_t *out, size_t cap, size_t *out_len);
int r3_peer_r1_recv_fobs(R3PeerState *st, const uint8_t *frame, size_t len, int peer_present);
int r3_peer_r2_build_sigmaf_and_prefix(R3PeerState *st, uint8_t *out, size_t cap, size_t *out_len);
int r3_peer_r3_recv_fm_and_suffix(R3PeerState *st, const uint8_t *frame, size_t len);
int r3_peer_r4_build_o(R3PeerState *st, uint8_t *out, size_t cap, size_t *out_len);
int r3_peer_r4_recv_o(R3PeerState *st, const uint8_t *frame, size_t len, int peer_present);
int r3_peer_r5_build_verify(R3PeerState *st, uint8_t *out, size_t cap, size_t *out_len);
int r3_peer_r6_recv_and_commit(R3PeerState *st, const uint8_t *frame, size_t len);
void r3_peer_abort(R3PeerState *st, int8_t err);

int r3_gw_init(R3GatewayState *st, uint16_t total_steps,
               const FieldElement *delta, const FieldElement *alpha,
               const int32_t L_q30[R3_NO][R3_NU],
               const uint8_t key_p1[32], const uint8_t key_p2[32], const uint8_t key_mask[32],
               uint8_t warm_start, const int32_t init_x_obs_q16[R3_NO], int32_t init_a0_q16);
int r3_gw_s0_build_gamma_u2_frag(R3GatewayState *st, uint8_t frag_idx, uint8_t *out, size_t cap, size_t *out_len);
int r3_gw_s0_recv_sigma0_pair(R3GatewayState *st, uint8_t frag_idx,
                              const uint8_t *p1_frame, size_t p1_len, int p1_present,
                              const uint8_t *p2_frame, size_t p2_len, int p2_present);
int r3_gw_precompute_step(R3GatewayState *st, uint16_t target_step);
int r3_gw_s05_configure_initial(R3GatewayState *st, uint8_t warm_start,
                                const int32_t init_x_obs_q16[R3_NO], int32_t init_a0_q16);
int r3_gw_s05_build_p1_init(R3GatewayState *st, uint8_t *out, size_t cap, size_t *out_len);
int r3_gw_s05_build_p2_init(R3GatewayState *st, uint8_t *out, size_t cap, size_t *out_len);
int r3_gw_s05_build_p2_warm(R3GatewayState *st, uint8_t *out, size_t cap, size_t *out_len);
int r3_gw_build_prep_frag(R3GatewayState *st, uint16_t target_step, uint8_t frag_idx,
                          uint8_t *out, size_t cap, size_t *out_len);
int r3_gw_r2_verify_gate1(R3GatewayState *st,
                          const uint8_t *p1_frame, size_t p1_len, int p1_present,
                          const uint8_t *p2_frame, size_t p2_len, int p2_present);
int r3_gw_r3_build_fm(R3GatewayState *st, const int32_t m_q16[R3_NM],
                      uint8_t *out, size_t cap, size_t *out_len);
int r3_gw_r5_verify_gate2(R3GatewayState *st,
                          const uint8_t *p1_frame, size_t p1_len, int p1_present,
                          const uint8_t *p2_frame, size_t p2_len, int p2_present,
                          int64_t *out_u_q32);
int r3_gw_r6_prepare_feedback(R3GatewayState *st, int64_t a_q32);
int r3_gw_r6_build_p1(R3GatewayState *st, uint8_t *out, size_t cap, size_t *out_len);
int r3_gw_r6_build_p2_fb(R3GatewayState *st, uint8_t *out, size_t cap, size_t *out_len);
int r3_gw_r6_build_p2_fa(R3GatewayState *st, uint8_t *out, size_t cap, size_t *out_len);
int r3_gw_build_control_msg(R3GatewayState *st, uint8_t tag, uint8_t *out, size_t cap, size_t *out_len);
void r3_gw_abort(R3GatewayState *st, int8_t err);

#endif
