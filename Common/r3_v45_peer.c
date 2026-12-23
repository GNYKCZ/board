#include "board_config.h"
#ifndef BOARD_ROLE_P1
#error BOARD_ROLE_P1 must be defined by board_config.h for ODR consistency
#endif
#include "r3_v45_types.h"
#include <string.h>

static void r3_wipe(void *ptr, size_t n)
{
    volatile uint8_t *p = (volatile uint8_t *)ptr;
    while (n-- != 0U) { *p++ = 0U; }
}

static unsigned r3_prep_elem_count(uint16_t step, uint16_t total_steps)
{
    return step == total_steps ? R3_PREP_FINAL_ELEMS : R3_PREP_FULL_ELEMS;
}

static uint8_t r3_prep_frag_total(uint16_t step, uint16_t total_steps)
{
    unsigned elems = r3_prep_elem_count(step, total_steps);
    return (uint8_t)((elems + R3_MAX_FRAG_ELEMS - 1U) / R3_MAX_FRAG_ELEMS);
}

void r3_peer_abort(R3PeerState *st, int8_t err)
{
    if (st == NULL) { return; }
    if (st->phase != R3_PEER_ABORTED) {
        st->last_error = err;
    }
    r3_wipe(st->y_work, sizeof(st->y_work));
    r3_wipe(st->gamma_y_work, sizeof(st->gamma_y_work));
    r3_wipe(st->scratch, sizeof(st->scratch));
    r3_wipe(&st->stream, sizeof(st->stream));
    st->phase = R3_PEER_ABORTED;
}

int r3_peer_init(R3PeerState *st, uint8_t party, uint16_t total_steps,
                 const FieldElement *delta_i, const uint8_t key[32],
                 const FieldElement *m_share_rom, const FieldElement *gm_share_rom)
{
    unsigned i;
    if (st == NULL || delta_i == NULL || key == NULL ||
        m_share_rom == NULL || gm_share_rom == NULL ||
        party > 1U || total_steps == 0U || !field_is_canonical(delta_i)) {
        return R3_ERR_ARG;
    }
#if defined(BOARD_ROLE_P1) && BOARD_ROLE_P1
    if (party != 0U) { return R3_ERR_ARG; }
#elif defined(BOARD_ROLE_P1) && !BOARD_ROLE_P1
    if (party != 1U) { return R3_ERR_ARG; }
#endif
    memset(st, 0, sizeof(*st));
    st->party = party;
    st->total_steps = total_steps;
    st->delta_i = *delta_i;
    memcpy(st->key, key, 32U);
    st->m_share_rom = m_share_rom;
    st->gm_share_rom = gm_share_rom;

    /* Stage 0: expand U_tilde_i[20] into A_i[20] and compute E_i = M_tilde_i - U_tilde_i into E[20]. */
    if (r3_stream_init(&st->stream, st->key, R3_DOM_STAGE0, (uint8_t)(party + 1U), 0U) != R3_OK) {
        r3_peer_abort(st, R3_ERR_STREAM);
        return R3_ERR_STREAM;
    }
    for (i = 0U; i < R3_MAT_ELEMS; ++i) {
        if (!field_is_canonical(&m_share_rom[i]) || !field_is_canonical(&gm_share_rom[i])) {
            r3_peer_abort(st, R3_ERR_CANON);
            return R3_ERR_CANON;
        }
        if (r3_stream_field(&st->stream, &st->A_i[i]) != R3_OK) {
            r3_peer_abort(st, R3_ERR_STREAM);
            return R3_ERR_STREAM;
        }
        p255_sub(&st->E[i], &m_share_rom[i], &st->A_i[i]);
    }
    if (party == 0U) {
        /* P1: expand Gamma^{U_tilde,obs}_1[0..9] into B_i[0..9]; stream stays at index 10. */
        for (i = 0U; i < R3_OBS_MAT_ELEMS; ++i) {
            if (r3_stream_field(&st->stream, &st->B_i[i]) != R3_OK) {
                r3_peer_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
        }
        st->phase = R3_PEER_S0_EXCHANGE_E;
    } else {
        st->phase = R3_PEER_S0_WAIT_GAMMA_U2;
    }
    st->step = 0U;
    st->frag_cursor = 0U;
    return R3_OK;
}

int r3_peer_s0_recv_gamma_u2(R3PeerState *st, const uint8_t *frame, size_t len)
{
    R3Frame hdr;
    FieldElement vals[R3_MAX_FRAG_ELEMS];
    size_t count = 0U;
    int rc;
    unsigned i, base;
    if (st == NULL || st->phase != R3_PEER_S0_WAIT_GAMMA_U2 || st->party != 1U) {
        return R3_ERR_ORDER;
    }
    rc = r3_frame_decode(&hdr, vals, R3_MAX_FRAG_ELEMS, &count, frame, len);
    if (rc != R3_OK) { r3_peer_abort(st, (int8_t)rc); return rc; }
    st->rx_bytes += (uint32_t)len;
    if (hdr.tag == R3_MSG_ABORT || (hdr.flags & R3_FLAG_ABORT) != 0U) {
        r3_peer_abort(st, R3_ERR_ABORTED);
        return R3_ERR_ABORTED;
    }
    if (hdr.tag != R3_MSG_S0_GAMMA_U2 || hdr.step != 0U ||
        hdr.frag_total != 5U || hdr.frag_idx != st->frag_cursor || count != 4U) {
        r3_peer_abort(st, R3_ERR_FRAG);
        return R3_ERR_FRAG;
    }
    base = (unsigned)hdr.frag_idx * 4U;
    for (i = 0U; i < 4U; ++i) {
        unsigned idx = base + i;
        if (idx < R3_OBS_MAT_ELEMS) {
            st->B_i[idx] = vals[i];
        } else {
#if !defined(BOARD_ROLE_P1) || !BOARD_ROLE_P1
            st->prep[idx - R3_OBS_MAT_ELEMS] = vals[i];
#endif
        }
    }
    ++st->frag_cursor;
    if (st->frag_cursor == 5U) {
        st->frag_cursor = 0U;
        st->phase = R3_PEER_S0_EXCHANGE_E;
    }
    return R3_OK;
}

int r3_peer_s0_build_e_frag(R3PeerState *st, uint8_t frag_idx, uint8_t *out, size_t cap, size_t *out_len)
{
    int rc;
    if (st == NULL || st->phase != R3_PEER_S0_EXCHANGE_E || frag_idx != st->frag_cursor || frag_idx >= 5U) {
        return R3_ERR_ORDER;
    }
    rc = r3_frame_encode(out, cap, out_len, R3_MSG_S0_E_SHARE, 0U, 0U, frag_idx, 5U,
                         &st->E[(unsigned)frag_idx * 4U], 4U);
    if (rc == R3_OK) { st->tx_bytes += (uint32_t)(*out_len); }
    return rc;
}

int r3_peer_s0_recv_e_frag(R3PeerState *st, const uint8_t *frame, size_t len, int peer_present)
{
    R3Frame hdr;
    FieldElement vals[R3_MAX_FRAG_ELEMS];
    size_t count = 0U;
    unsigned i, base;
    if (st == NULL || st->phase != R3_PEER_S0_EXCHANGE_E || st->frag_cursor >= 5U) {
        return R3_ERR_ORDER;
    }
    if (!peer_present || frame == NULL ||
        r3_frame_decode(&hdr, vals, R3_MAX_FRAG_ELEMS, &count, frame, len) != R3_OK ||
        hdr.tag != R3_MSG_S0_E_SHARE || hdr.step != 0U ||
        hdr.frag_total != 5U || hdr.frag_idx != st->frag_cursor || count != 4U) {
        st->peer_missing = 1U;
    } else {
        st->rx_bytes += (uint32_t)len;
        base = (unsigned)hdr.frag_idx * 4U;
        for (i = 0U; i < 4U; ++i) {
            p255_add(&st->E[base + i], &st->E[base + i], &vals[i]);
        }
    }
    ++st->frag_cursor;
    if (st->frag_cursor == 5U) {
        st->frag_cursor = 0U;
        st->phase = R3_PEER_S0_SEND_SIGMA0;
    }
    return R3_OK;
}

int r3_peer_s0_build_sigma0_frag(R3PeerState *st, uint8_t frag_idx, uint8_t *out, size_t cap, size_t *out_len)
{
    FieldElement sigma[4];
    unsigned i, base;
    int rc;
    if (st == NULL || st->phase != R3_PEER_S0_SEND_SIGMA0 || frag_idx != st->frag_cursor || frag_idx >= 5U) {
        return R3_ERR_ORDER;
    }
    if (st->peer_missing) {
        rc = r3_frame_encode(out, cap, out_len, R3_MSG_S0_SIGMA0, R3_FLAG_MISSING_PEER,
                             0U, frag_idx, 5U, NULL, 0U);
        if (rc == R3_OK) {
            st->tx_bytes += (uint32_t)(*out_len);
            ++st->frag_cursor;
            if (st->frag_cursor == 5U) {
                st->frag_cursor = 0U;
                st->phase = R3_PEER_S05_WAIT_INIT;
            }
        }
        return rc;
    }
    base = (unsigned)frag_idx * 4U;
    for (i = 0U; i < 4U; ++i) {
        unsigned idx = base + i;
        FieldElement gamma_u, prod, diff;
        if (idx < R3_OBS_MAT_ELEMS) {
            gamma_u = st->B_i[idx];
        } else if (st->party == 0U) {
            if (r3_stream_field(&st->stream, &gamma_u) != R3_OK) {
                r3_peer_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
        } else {
#if !defined(BOARD_ROLE_P1) || !BOARD_ROLE_P1
            gamma_u = st->prep[idx - R3_OBS_MAT_ELEMS];
#else
            r3_peer_abort(st, R3_ERR_ORDER);
            return R3_ERR_ORDER;
#endif
        }
        (void)field_mul(&prod, &st->delta_i, &st->E[idx]);
        p255_sub(&diff, &st->gm_share_rom[idx], &gamma_u);
        p255_sub(&sigma[i], &diff, &prod);
    }
    rc = r3_frame_encode(out, cap, out_len, R3_MSG_S0_SIGMA0, 0U, 0U, frag_idx, 5U, sigma, 4U);
    if (rc == R3_OK) {
        st->tx_bytes += (uint32_t)(*out_len);
        ++st->frag_cursor;
        if (st->frag_cursor == 5U) {
            st->frag_cursor = 0U;
            st->got_s05_init = 0U;
            st->got_s05_warm = 0U;
            st->prep_frags_mask = 0U;
            st->phase = R3_PEER_S05_WAIT_INIT;
        }
    }
    return rc;
}

static void r3_peer_commit_stage0_matrices(R3PeerState *st)
{
    unsigned i;
    if (st->party == 0U) {
        for (i = 0U; i < R3_MAT_ELEMS; ++i) {
            p255_add(&st->A_i[i], &st->A_i[i], &st->E[i]);
        }
    }
    for (i = 0U; i < R3_OBS_MAT_ELEMS; ++i) {
        FieldElement prod;
        (void)field_mul(&prod, &st->delta_i, &st->E[i]);
        p255_add(&st->B_i[i], &st->B_i[i], &prod);
    }
}

static int r3_peer_maybe_finish_s05(R3PeerState *st)
{
    uint8_t want_mask;
    if (!st->got_s05_init) { return R3_OK; }
    if (st->party == 0U) {
        st->step = 1U;
        st->peer_missing = 0U;
        st->phase = R3_PEER_R1_EXCHANGE_F;
        return R3_OK;
    }
    if (st->warm_start && !st->got_s05_warm) { return R3_OK; }
    want_mask = (uint8_t)((1U << r3_prep_frag_total(1U, st->total_steps)) - 1U);
    if (st->prep_frags_mask != want_mask) { return R3_OK; }
    st->step = 1U;
    st->peer_missing = 0U;
    st->phase = R3_PEER_R1_EXCHANGE_F;
    return R3_OK;
}

int r3_peer_s05_recv(R3PeerState *st, const uint8_t *frame, size_t len)
{
    R3Frame hdr;
    FieldElement vals[R3_MAX_FRAG_ELEMS];
    size_t count = 0U;
    int rc;
    unsigned i;
    if (st == NULL || st->phase != R3_PEER_S05_WAIT_INIT) { return R3_ERR_ORDER; }
    rc = r3_frame_decode(&hdr, vals, R3_MAX_FRAG_ELEMS, &count, frame, len);
    if (rc != R3_OK) { r3_peer_abort(st, (int8_t)rc); return rc; }
    st->rx_bytes += (uint32_t)len;
    if (hdr.tag == R3_MSG_ABORT || (hdr.flags & R3_FLAG_ABORT) != 0U) {
        r3_peer_abort(st, R3_ERR_ABORTED);
        return R3_ERR_ABORTED;
    }
    if (hdr.tag == R3_MSG_S05_INIT) {
        if (st->got_s05_init || hdr.step != 1U || hdr.frag_idx != 0U || hdr.frag_total != 1U || count != 1U) {
            r3_peer_abort(st, R3_ERR_FRAG);
            return R3_ERR_FRAG;
        }
        /* Gate 0 confirmed by G: commit A_i and B_i permanently. */
        r3_peer_commit_stage0_matrices(st);
        st->f_x[2] = vals[0];
        st->warm_start = (hdr.flags & R3_FLAG_WARM_START) != 0U ? 1U : 0U;
        if (!st->warm_start) {
            memset(st->x_obs, 0, sizeof(st->x_obs));
            memset(st->gamma_x_obs, 0, sizeof(st->gamma_x_obs));
        } else if (st->party == 0U) {
            if (r3_stream_init(&st->stream, st->key, R3_DOM_WARM_INIT, 1U, 0U) != R3_OK) {
                r3_peer_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
            for (i = 0U; i < R3_NO; ++i) {
                if (r3_stream_field(&st->stream, &st->x_obs[i]) != R3_OK) {
                    r3_peer_abort(st, R3_ERR_STREAM);
                    return R3_ERR_STREAM;
                }
            }
            for (i = 0U; i < R3_NO; ++i) {
                if (r3_stream_field(&st->stream, &st->gamma_x_obs[i]) != R3_OK) {
                    r3_peer_abort(st, R3_ERR_STREAM);
                    return R3_ERR_STREAM;
                }
            }
        }
        st->got_s05_init = 1U;
        return r3_peer_maybe_finish_s05(st);
    }
    if (hdr.tag == R3_MSG_S05_WARM_STATE && st->party == 1U) {
        if (st->got_s05_warm || hdr.step != 1U || hdr.frag_idx != 0U || hdr.frag_total != 1U || count != 4U) {
            r3_peer_abort(st, R3_ERR_FRAG);
            return R3_ERR_FRAG;
        }
        st->x_obs[0] = vals[0];
        st->x_obs[1] = vals[1];
        st->gamma_x_obs[0] = vals[2];
        st->gamma_x_obs[1] = vals[3];
        st->got_s05_warm = 1U;
        return r3_peer_maybe_finish_s05(st);
    }
    if (hdr.tag == R3_MSG_PREP && st->party == 1U) {
#if !defined(BOARD_ROLE_P1) || !BOARD_ROLE_P1
        uint8_t expect_total = r3_prep_frag_total(1U, st->total_steps);
        unsigned total_elems = r3_prep_elem_count(1U, st->total_steps);
        unsigned base = (unsigned)hdr.frag_idx * R3_MAX_FRAG_ELEMS;
        unsigned expect_cnt;
        if (hdr.step != 1U || hdr.frag_total != expect_total || hdr.frag_idx >= expect_total) {
            r3_peer_abort(st, R3_ERR_FRAG);
            return R3_ERR_FRAG;
        }
        expect_cnt = total_elems - base;
        if (expect_cnt > R3_MAX_FRAG_ELEMS) { expect_cnt = R3_MAX_FRAG_ELEMS; }
        if (count != expect_cnt) {
            r3_peer_abort(st, R3_ERR_FRAG);
            return R3_ERR_FRAG;
        }
        for (i = 0U; i < expect_cnt; ++i) { st->prep[base + i] = vals[i]; }
        st->prep_frags_mask |= (uint8_t)(1U << hdr.frag_idx);
        return r3_peer_maybe_finish_s05(st);
#endif
    }
    r3_peer_abort(st, R3_ERR_TAG);
    return R3_ERR_TAG;
}

/* =========================================================================
 * Online 6-round serial control loop (k = 1 .. N)
 * ========================================================================= */

int r3_peer_r1_build_fobs(R3PeerState *st, uint8_t *out, size_t cap, size_t *out_len)
{
    unsigned i;
    int rc;
    if (st == NULL || st->phase != R3_PEER_R1_EXCHANGE_F) { return R3_ERR_ORDER; }
    st->peer_missing = 0U;
    if (r3_stream_init(&st->stream, st->key, R3_DOM_STEP, (uint8_t)(st->party + 1U), st->step) != R3_OK) {
        r3_peer_abort(st, R3_ERR_STREAM);
        return R3_ERR_STREAM;
    }
    for (i = 0U; i < R3_NS; ++i) {
        if (r3_stream_field(&st->stream, &st->v_i[i]) != R3_OK) {
            r3_peer_abort(st, R3_ERR_STREAM);
            return R3_ERR_STREAM;
        }
    }
    for (i = 0U; i < R3_NO; ++i) {
        p255_sub(&st->scratch[i], &st->x_obs[i], &st->v_i[i]);
    }
    rc = r3_frame_encode(out, cap, out_len, R3_MSG_R1_FOBS, 0U, st->step, 0U, 1U, st->scratch, R3_NO);
    if (rc == R3_OK) { st->tx_bytes += (uint32_t)(*out_len); }
    return rc;
}

int r3_peer_r1_recv_fobs(R3PeerState *st, const uint8_t *frame, size_t len, int peer_present)
{
    R3Frame hdr;
    FieldElement vals[R3_NO];
    size_t count = 0U;
    unsigned i;
    if (st == NULL || st->phase != R3_PEER_R1_EXCHANGE_F) { return R3_ERR_ORDER; }
    if (!peer_present || frame == NULL ||
        r3_frame_decode(&hdr, vals, R3_NO, &count, frame, len) != R3_OK ||
        hdr.tag != R3_MSG_R1_FOBS || hdr.step != st->step ||
        hdr.frag_idx != 0U || hdr.frag_total != 1U || count != R3_NO) {
        st->peer_missing = 1U;
    } else {
        st->rx_bytes += (uint32_t)len;
        for (i = 0U; i < R3_NO; ++i) {
            p255_add(&st->f_x[i], &st->scratch[i], &vals[i]);
        }
    }
    st->phase = R3_PEER_R2_SEND_SIGMAF;
    return R3_OK;
}

int r3_peer_r2_build_sigmaf_and_prefix(R3PeerState *st, uint8_t *out, size_t cap, size_t *out_len)
{
    FieldElement gv[R3_NS];
    FieldElement z_i[R3_NR_AUG];
    FieldElement gz_i[R3_NO];
    FieldElement sigma_f[R3_NO];
    unsigned r, c;
    int rc;

    if (st == NULL || st->phase != R3_PEER_R2_SEND_SIGMAF) { return R3_ERR_ORDER; }
    if (st->peer_missing) {
        rc = r3_frame_encode(out, cap, out_len, R3_MSG_R2_SIGMAF, R3_FLAG_MISSING_PEER,
                             st->step, 0U, 1U, NULL, 0U);
        if (rc == R3_OK) {
            st->tx_bytes += (uint32_t)(*out_len);
            st->phase = R3_PEER_R3_WAIT_FM;
        }
        return rc;
    }
    if (st->party == 0U) {
        for (c = 0U; c < R3_NS; ++c) {
            if (r3_stream_field(&st->stream, &gv[c]) != R3_OK) {
                r3_peer_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
        }
        for (r = 0U; r < R3_NR_AUG; ++r) {
            if (r3_stream_field(&st->stream, &z_i[r]) != R3_OK) {
                r3_peer_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
        }
        for (r = 0U; r < R3_NO; ++r) {
            if (r3_stream_field(&st->stream, &gz_i[r]) != R3_OK) {
                r3_peer_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
        }
    } else {
#if !defined(BOARD_ROLE_P1) || !BOARD_ROLE_P1
        memcpy(gv, &st->prep[R3_PREP_OFF_GAMMA_V], sizeof(gv));
        memcpy(z_i, &st->prep[R3_PREP_OFF_Z], sizeof(z_i));
        memcpy(gz_i, &st->prep[R3_PREP_OFF_GAMMA_Z], sizeof(gz_i));
#else
        r3_peer_abort(st, R3_ERR_ORDER);
        return R3_ERR_ORDER;
#endif
    }

    /* sigma_{k,i}^F = <gamma(X_k^obs)>_i - Gamma^{V,obs}_{k,i} - Delta_i * F_k^obs */
    for (r = 0U; r < R3_NO; ++r) {
        FieldElement prod, diff;
        (void)field_mul(&prod, &st->delta_i, &st->f_x[r]);
        p255_sub(&diff, &st->gamma_x_obs[r], &gv[r]);
        p255_sub(&sigma_f[r], &diff, &prod);
    }

    /* Prefix Y_{k,i}^{pre} = Z_{k,i} + E * V_{k,i} + A_i^x * F_k^x (8 products + 1 base <= 10) */
    for (r = 0U; r < R3_NR_AUG; ++r) {
        FieldAccumulator acc;
        field_acc_init(&acc, &z_i[r]);
        for (c = 0U; c < R3_NS; ++c) {
            field_acc_product_canonical(&acc, &st->E[r * R3_NS + c], &st->v_i[c]);
        }
        for (c = 0U; c < R3_NX; ++c) {
            field_acc_product_canonical(&acc, &st->A_i[r * R3_NS + c], &st->f_x[c]);
        }
        (void)field_acc_finish(&st->y_work[r], &acc);
    }

    /* Prefix MAC Gamma^{Y,pre}_{k,i} = Gamma^{Z,obs}_{k,i} + E^obs * Gamma^V_{k,i} + B_i^x * F_k^x */
    for (r = 0U; r < R3_NO; ++r) {
        FieldAccumulator acc;
        field_acc_init(&acc, &gz_i[r]);
        for (c = 0U; c < R3_NS; ++c) {
            field_acc_product_canonical(&acc, &st->E[r * R3_NS + c], &gv[c]);
        }
        for (c = 0U; c < R3_NX; ++c) {
            field_acc_product_canonical(&acc, &st->B_i[r * R3_NS + c], &st->f_x[c]);
        }
        (void)field_acc_finish(&st->gamma_y_work[r], &acc);
    }

    rc = r3_frame_encode(out, cap, out_len, R3_MSG_R2_SIGMAF, 0U, st->step, 0U, 1U, sigma_f, R3_NO);
    if (rc == R3_OK) {
        st->tx_bytes += (uint32_t)(*out_len);
        st->phase = R3_PEER_R3_WAIT_FM;
    }
    return rc;
}

int r3_peer_r3_recv_fm_and_suffix(R3PeerState *st, const uint8_t *frame, size_t len)
{
    R3Frame hdr;
    FieldElement fm[R3_NM];
    size_t count = 0U;
    unsigned r, c;
    int rc;

    if (st == NULL || st->phase != R3_PEER_R3_WAIT_FM) { return R3_ERR_ORDER; }
    rc = r3_frame_decode(&hdr, fm, R3_NM, &count, frame, len);
    if (rc != R3_OK) { r3_peer_abort(st, (int8_t)rc); return rc; }
    st->rx_bytes += (uint32_t)len;
    if (hdr.tag == R3_MSG_ABORT || (hdr.flags & R3_FLAG_ABORT) != 0U) {
        r3_peer_abort(st, R3_ERR_ABORTED);
        return R3_ERR_ABORTED;
    }
    if (hdr.tag != R3_MSG_R3_FM || hdr.step != st->step ||
        hdr.frag_idx != 0U || hdr.frag_total != 1U || count != R3_NM) {
        r3_peer_abort(st, R3_ERR_TAG);
        return R3_ERR_TAG;
    }

    /* Local suffix: <Y_tilde_k>_i = Y_{k,i}^{pre} + A_i^m * F_k^m (2 products + 1 base) */
    for (r = 0U; r < R3_NR_AUG; ++r) {
        FieldAccumulator acc;
        field_acc_init(&acc, &st->y_work[r]);
        for (c = 0U; c < R3_NM; ++c) {
            field_acc_product_canonical(&acc, &st->A_i[r * R3_NS + R3_NX + c], &fm[c]);
        }
        (void)field_acc_finish(&st->y_work[r], &acc);
    }
    /* Local suffix MAC: <gamma(Y_k^obs)>_i = Gamma^{Y,pre}_{k,i} + B_i^m * F_k^m */
    for (r = 0U; r < R3_NO; ++r) {
        FieldAccumulator acc;
        field_acc_init(&acc, &st->gamma_y_work[r]);
        for (c = 0U; c < R3_NM; ++c) {
            field_acc_product_canonical(&acc, &st->B_i[r * R3_NS + R3_NX + c], &fm[c]);
        }
        (void)field_acc_finish(&st->gamma_y_work[r], &acc);
    }

    st->peer_missing = 0U;
    st->phase = (st->step == st->total_steps) ? R3_PEER_R5_SEND_VERIFY : R3_PEER_R4_EXCHANGE_O;
    return R3_OK;
}

int r3_peer_r4_build_o(R3PeerState *st, uint8_t *out, size_t cap, size_t *out_len)
{
    static const FieldElement half_s = {{32768U, 0U, 0U, 0U, 0U, 0U, 0U, 0U}};
    FieldElement h_i[R3_NO], gh_i[R3_NO], ell_i[R3_NO], gell_i[R3_NO];
    FieldElement delta_half;
    unsigned j;
    int rc;

    if (st == NULL || st->phase != R3_PEER_R4_EXCHANGE_O || st->step >= st->total_steps) {
        return R3_ERR_ORDER;
    }
    for (j = 0U; j < R3_NO; ++j) {
        if (r3_stream_h237(&st->stream, &h_i[j]) != R3_OK) {
            r3_peer_abort(st, R3_ERR_STREAM);
            return R3_ERR_STREAM;
        }
    }
    if (st->party == 0U) {
        for (j = 0U; j < R3_NO; ++j) {
            if (r3_stream_field(&st->stream, &gh_i[j]) != R3_OK) {
                r3_peer_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
        }
        for (j = 0U; j < R3_NO; ++j) {
            if (r3_stream_field(&st->stream, &ell_i[j]) != R3_OK) {
                r3_peer_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
        }
        for (j = 0U; j < R3_NO; ++j) {
            if (r3_stream_field(&st->stream, &gell_i[j]) != R3_OK) {
                r3_peer_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
        }
    } else {
#if !defined(BOARD_ROLE_P1) || !BOARD_ROLE_P1
        memcpy(gh_i, &st->prep[R3_PREP_OFF_GAMMA_H], sizeof(gh_i));
        memcpy(ell_i, &st->prep[R3_PREP_OFF_ELL], sizeof(ell_i));
        memcpy(gell_i, &st->prep[R3_PREP_OFF_GAMMA_ELL], sizeof(gell_i));
#else
        r3_peer_abort(st, R3_ERR_ORDER);
        return R3_ERR_ORDER;
#endif
    }

    (void)field_mul(&delta_half, &st->delta_i, &half_s);
    for (j = 0U; j < R3_NO; ++j) {
        FieldElement sh, r_val, sgh, r_mac;
        /* <R_{k,j}>_i = S*h_{k,j,i} + ell_{k,j,i} + 1_{i=1}*(S/2) */
        p255_scale(&sh, &h_i[j]);
        p255_add(&r_val, &sh, &ell_i[j]);
        if (st->party == 0U) { p255_add(&r_val, &r_val, &half_s); }
        p255_add(&st->scratch[j], &st->y_work[j], &r_val);

        /* <gamma(R_{k,j})>_i = S*Gamma^H_{k,j,i} + Gamma^ell_{k,j,i} + Delta_i*(S/2) */
        p255_scale(&sgh, &gh_i[j]);
        p255_add(&r_mac, &sgh, &gell_i[j]);
        p255_add(&r_mac, &r_mac, &delta_half);
        /* Save <gamma(Y_k^obs)>_i + <gamma(R_k)>_i in v_i[j] (reused scratch) for Round 4 recv */
        p255_add(&st->v_i[j], &st->gamma_y_work[j], &r_mac);

        /* Stage truncation numerators (DO NOT commit x_obs / gamma_x_obs yet!) */
        p255_add(&st->y_work[j], &st->y_work[j], &ell_i[j]);
        p255_add(&st->gamma_y_work[j], &st->gamma_y_work[j], &gell_i[j]);
    }
    rc = r3_frame_encode(out, cap, out_len, R3_MSG_R4_O, 0U, st->step, 0U, 1U, st->scratch, R3_NO);
    if (rc == R3_OK) { st->tx_bytes += (uint32_t)(*out_len); }
    return rc;
}

int r3_peer_r4_recv_o(R3PeerState *st, const uint8_t *frame, size_t len, int peer_present)
{
    R3Frame hdr;
    FieldElement vals[R3_NO];
    size_t count = 0U;
    unsigned j;

    if (st == NULL || st->phase != R3_PEER_R4_EXCHANGE_O) { return R3_ERR_ORDER; }
    if (!peer_present || frame == NULL ||
        r3_frame_decode(&hdr, vals, R3_NO, &count, frame, len) != R3_OK ||
        hdr.tag != R3_MSG_R4_O || hdr.step != st->step ||
        hdr.frag_idx != 0U || hdr.frag_total != 1U || count != R3_NO) {
        st->peer_missing = 1U;
    } else {
        st->rx_bytes += (uint32_t)len;
        for (j = 0U; j < R3_NO; ++j) {
            FieldElement opened, prod;
            p255_add(&opened, &st->scratch[j], &vals[j]);
            st->rem[j] = r3_rem_from_opened(&opened);
            (void)field_mul(&prod, &st->delta_i, &opened);
            p255_sub(&st->scratch[j], &st->v_i[j], &prod);
        }
    }
    st->phase = R3_PEER_R5_SEND_VERIFY;
    return R3_OK;
}

int r3_peer_r5_build_verify(R3PeerState *st, uint8_t *out, size_t cap, size_t *out_len)
{
    FieldElement elems[4];
    int rc;
    if (st == NULL || st->phase != R3_PEER_R5_SEND_VERIFY) { return R3_ERR_ORDER; }
    if (st->peer_missing) {
        rc = r3_frame_encode(out, cap, out_len, R3_MSG_R5_VERIFY, R3_FLAG_MISSING_PEER,
                             st->step, 0U, 1U, NULL, 0U);
    } else if (st->step == st->total_steps) {
        elems[0] = st->y_work[2];
        elems[1] = st->y_work[3];
        rc = r3_frame_encode(out, cap, out_len, R3_MSG_R5_VERIFY, R3_FLAG_FINAL_STEP,
                             st->step, 0U, 1U, elems, 2U);
    } else {
        elems[0] = st->scratch[0];
        elems[1] = st->scratch[1];
        elems[2] = st->y_work[2];
        elems[3] = st->y_work[3];
        rc = r3_frame_encode(out, cap, out_len, R3_MSG_R5_VERIFY, 0U,
                             st->step, 0U, 1U, elems, 4U);
    }
    if (rc == R3_OK) {
        st->tx_bytes += (uint32_t)(*out_len);
        st->got_r6_fb = 0U;
        st->got_r6_fa = 0U;
        st->prep_frags_mask = 0U;
        st->phase = R3_PEER_R6_WAIT_FB;
    }
    return rc;
}

static int r3_peer_commit_round6(R3PeerState *st, const FieldElement d_i[R3_NO], const FieldElement gd_i[R3_NO])
{
    unsigned j;
    for (j = 0U; j < R3_NO; ++j) {
        FieldElement rem_f, val_num, val_unscaled, delta_rem, mac_num, mac_unscaled;
        (void)field_from_i64(&rem_f, (int64_t)st->rem[j]);

        val_num = st->y_work[j];
        if (st->party == 0U) { p255_sub(&val_num, &val_num, &rem_f); }
        p255_unscale(&val_unscaled, &val_num);
        p255_add(&st->x_obs[j], &val_unscaled, &d_i[j]);

        (void)field_mul(&delta_rem, &st->delta_i, &rem_f);
        p255_sub(&mac_num, &st->gamma_y_work[j], &delta_rem);
        p255_unscale(&mac_unscaled, &mac_num);
        p255_add(&st->gamma_x_obs[j], &mac_unscaled, &gd_i[j]);
    }
    ++st->step;
    st->peer_missing = 0U;
    st->phase = R3_PEER_R1_EXCHANGE_F;
    return R3_OK;
}

int r3_peer_r6_recv_and_commit(R3PeerState *st, const uint8_t *frame, size_t len)
{
    R3Frame hdr;
    FieldElement vals[R3_MAX_FRAG_ELEMS];
    size_t count = 0U;
    int rc;

    if (st == NULL || st->phase != R3_PEER_R6_WAIT_FB) { return R3_ERR_ORDER; }
    rc = r3_frame_decode(&hdr, vals, R3_MAX_FRAG_ELEMS, &count, frame, len);
    if (rc != R3_OK) { r3_peer_abort(st, (int8_t)rc); return rc; }
    st->rx_bytes += (uint32_t)len;
    if (hdr.tag == R3_MSG_ABORT || (hdr.flags & R3_FLAG_ABORT) != 0U) {
        r3_peer_abort(st, R3_ERR_ABORTED);
        return R3_ERR_ABORTED;
    }
    if (hdr.tag == R3_MSG_DONE) {
        if (st->step != st->total_steps || count != 0U) {
            r3_peer_abort(st, R3_ERR_STEP);
            return R3_ERR_STEP;
        }
        st->phase = R3_PEER_DONE;
        return R3_OK;
    }
    if (st->step >= st->total_steps) {
        r3_peer_abort(st, R3_ERR_STEP);
        return R3_ERR_STEP;
    }
    if (st->party == 0U) {
        FieldElement d1[R3_NO], gd1[R3_NO];
        unsigned j;
        if (hdr.tag != R3_MSG_R6_P1 || hdr.step != st->step ||
            hdr.frag_idx != 0U || hdr.frag_total != 1U || count != 1U) {
            r3_peer_abort(st, R3_ERR_TAG);
            return R3_ERR_TAG;
        }
        st->f_x[2] = vals[0];
        if (r3_stream_init(&st->stream, st->key, R3_DOM_STEP_FB, 1U, st->step) != R3_OK) {
            r3_peer_abort(st, R3_ERR_STREAM);
            return R3_ERR_STREAM;
        }
        for (j = 0U; j < R3_NO; ++j) {
            if (r3_stream_field(&st->stream, &d1[j]) != R3_OK) {
                r3_peer_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
        }
        for (j = 0U; j < R3_NO; ++j) {
            if (r3_stream_field(&st->stream, &gd1[j]) != R3_OK) {
                r3_peer_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
        }
        return r3_peer_commit_round6(st, d1, gd1);
    } else {
#if !defined(BOARD_ROLE_P1) || !BOARD_ROLE_P1
        uint16_t next_step = (uint16_t)(st->step + 1U);
        uint8_t expect_total = r3_prep_frag_total(next_step, st->total_steps);
        uint8_t want_mask = (uint8_t)((1U << expect_total) - 1U);
        if (hdr.tag == R3_MSG_R6_P2_FB) {
            if (st->got_r6_fb || hdr.step != st->step || hdr.frag_idx != 0U || hdr.frag_total != 1U || count != 4U) {
                r3_peer_abort(st, R3_ERR_FRAG);
                return R3_ERR_FRAG;
            }
            st->fb_d2[0] = vals[0];
            st->fb_d2[1] = vals[1];
            st->fb_gd2[0] = vals[2];
            st->fb_gd2[1] = vals[3];
            st->got_r6_fb = 1U;
        } else if (hdr.tag == R3_MSG_R6_P2_FA) {
            if (st->got_r6_fa || hdr.step != st->step || hdr.frag_idx != 0U || hdr.frag_total != 1U || count != 1U) {
                r3_peer_abort(st, R3_ERR_FRAG);
                return R3_ERR_FRAG;
            }
            st->f_x[2] = vals[0];
            st->got_r6_fa = 1U;
        } else if (hdr.tag == R3_MSG_PREP) {
            unsigned total_elems = r3_prep_elem_count(next_step, st->total_steps);
            unsigned base = (unsigned)hdr.frag_idx * R3_MAX_FRAG_ELEMS;
            unsigned expect_cnt, i;
            if (hdr.step != next_step || hdr.frag_total != expect_total || hdr.frag_idx >= expect_total) {
                r3_peer_abort(st, R3_ERR_FRAG);
                return R3_ERR_FRAG;
            }
            expect_cnt = total_elems - base;
            if (expect_cnt > R3_MAX_FRAG_ELEMS) { expect_cnt = R3_MAX_FRAG_ELEMS; }
            if (count != expect_cnt) {
                r3_peer_abort(st, R3_ERR_FRAG);
                return R3_ERR_FRAG;
            }
            for (i = 0U; i < expect_cnt; ++i) { st->prep[base + i] = vals[i]; }
            st->prep_frags_mask |= (uint8_t)(1U << hdr.frag_idx);
        } else {
            r3_peer_abort(st, R3_ERR_TAG);
            return R3_ERR_TAG;
        }
        if (st->got_r6_fb && st->got_r6_fa && st->prep_frags_mask == want_mask) {
            return r3_peer_commit_round6(st, st->fb_d2, st->fb_gd2);
        }
        return R3_OK;
#else
        r3_peer_abort(st, R3_ERR_ORDER);
        return R3_ERR_ORDER;
#endif
    }
}
