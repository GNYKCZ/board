#include "r3_v45_types.h"
#include <string.h>

static void r3_gw_wipe(void *ptr, size_t n)
{
    volatile uint8_t *p = (volatile uint8_t *)ptr;
    while (n-- != 0U) { *p++ = 0U; }
}

static unsigned r3_gw_prep_elems(uint16_t step, uint16_t total_steps)
{
    return step == total_steps ? R3_PREP_FINAL_ELEMS : R3_PREP_FULL_ELEMS;
}

static uint8_t r3_gw_prep_frags(uint16_t step, uint16_t total_steps)
{
    unsigned elems = r3_gw_prep_elems(step, total_steps);
    return (uint8_t)((elems + R3_MAX_FRAG_ELEMS - 1U) / R3_MAX_FRAG_ELEMS);
}

void r3_gw_abort(R3GatewayState *st, int8_t err)
{
    if (st == NULL) { return; }
    if (st->phase != R3_GW_ABORTED) {
        st->last_error = err;
    }
    r3_gw_wipe(st->prep_p2, sizeof(st->prep_p2));
    r3_gw_wipe(&st->stream, sizeof(st->stream));
    st->phase = R3_GW_ABORTED;
}

int r3_gw_precompute_step(R3GatewayState *st, uint16_t target_step)
{
    R3Stream s2;
    FieldElement v_tot[R3_NS], z_tot[R3_NR_AUG];
    unsigned r, c, j;

    if (st == NULL || target_step == 0U || target_step > st->total_steps) {
        return R3_ERR_ARG;
    }
    if (st->precomputed_step == target_step) {
        return R3_OK;
    }
    if (r3_stream_init(&st->stream, st->key_p1, R3_DOM_STEP, 1U, target_step) != R3_OK ||
        r3_stream_init(&s2, st->key_p2, R3_DOM_STEP, 2U, target_step) != R3_OK) {
        return R3_ERR_STREAM;
    }

    /* 1. V_k = V_{k,1} + V_{k,2} */
    for (c = 0U; c < R3_NS; ++c) {
        FieldElement v1, v2;
        if (r3_stream_field(&st->stream, &v1) != R3_OK ||
            r3_stream_field(&s2, &v2) != R3_OK) {
            return R3_ERR_STREAM;
        }
        p255_add(&v_tot[c], &v1, &v2);
    }
    if (target_step == 1U) {
        memcpy(st->v_total, v_tot, sizeof(v_tot));
    } else {
        memcpy(st->next_v_total, v_tot, sizeof(v_tot));
    }

    /* 2. Gamma^V_{k,2} = Delta * V_k - Gamma^V_{k,1} */
    for (c = 0U; c < R3_NS; ++c) {
        FieldElement gv1, dv;
        if (r3_stream_field(&st->stream, &gv1) != R3_OK) { return R3_ERR_STREAM; }
        (void)field_mul(&dv, &st->delta, &v_tot[c]);
        p255_sub(&st->prep_p2[R3_PREP_OFF_GAMMA_V + c], &dv, &gv1);
    }

    /* 3. Z_k = U_tilde * V_k (5 products per row <= 10) and Z_{k,2} = Z_k - Z_{k,1} */
    for (r = 0U; r < R3_NR_AUG; ++r) {
        FieldAccumulator acc;
        FieldElement z1;
        field_acc_init(&acc, NULL);
        for (c = 0U; c < R3_NS; ++c) {
            field_acc_product_canonical(&acc, &st->u_tilde[r * R3_NS + c], &v_tot[c]);
        }
        (void)field_acc_finish(&z_tot[r], &acc);
        if (r3_stream_field(&st->stream, &z1) != R3_OK) { return R3_ERR_STREAM; }
        p255_sub(&st->prep_p2[R3_PREP_OFF_Z + r], &z_tot[r], &z1);
    }

    /* 4. Gamma^{Z,obs}_{k,2} = Delta * Z_k^obs - Gamma^{Z,obs}_{k,1} */
    for (r = 0U; r < R3_NO; ++r) {
        FieldElement gz1, dz;
        if (r3_stream_field(&st->stream, &gz1) != R3_OK) { return R3_ERR_STREAM; }
        (void)field_mul(&dz, &st->delta, &z_tot[r]);
        p255_sub(&st->prep_p2[R3_PREP_OFF_GAMMA_Z + r], &dz, &gz1);
    }

    /* 5. Non-final step truncation masks: Gamma^H_{k,2}, ell_{k,2}, Gamma^ell_{k,2} */
    if (target_step < st->total_steps) {
        FieldElement h1[R3_NO], h2[R3_NO], ell_f[R3_NO];
        R3Stream smask;
        for (j = 0U; j < R3_NO; ++j) {
            if (r3_stream_h237(&st->stream, &h1[j]) != R3_OK ||
                r3_stream_h237(&s2, &h2[j]) != R3_OK) {
                return R3_ERR_STREAM;
            }
        }
        for (j = 0U; j < R3_NO; ++j) {
            FieldElement gh1, h_sum, dh;
            if (r3_stream_field(&st->stream, &gh1) != R3_OK) { return R3_ERR_STREAM; }
            p255_add(&h_sum, &h1[j], &h2[j]);
            (void)field_mul(&dh, &st->delta, &h_sum);
            p255_sub(&st->prep_p2[R3_PREP_OFF_GAMMA_H + j], &dh, &gh1);
        }
        if (r3_stream_init(&smask, st->key_mask, R3_DOM_ELL_MASK, 0U, target_step) != R3_OK) {
            return R3_ERR_STREAM;
        }
        for (j = 0U; j < R3_NO; ++j) {
            int32_t ell_int = 0;
            FieldElement ell1;
            if (r3_stream_i16_centered(&smask, &ell_int) != R3_OK ||
                r3_stream_field(&st->stream, &ell1) != R3_OK) {
                return R3_ERR_STREAM;
            }
            (void)field_from_i64(&ell_f[j], (int64_t)ell_int);
            p255_sub(&st->prep_p2[R3_PREP_OFF_ELL + j], &ell_f[j], &ell1);
        }
        for (j = 0U; j < R3_NO; ++j) {
            FieldElement gell1, dell;
            if (r3_stream_field(&st->stream, &gell1) != R3_OK) { return R3_ERR_STREAM; }
            (void)field_mul(&dell, &st->delta, &ell_f[j]);
            p255_sub(&st->prep_p2[R3_PREP_OFF_GAMMA_ELL + j], &dell, &gell1);
        }
        r3_gw_wipe(&smask, sizeof(smask));
    }
    r3_gw_wipe(&s2, sizeof(s2));
    st->precomputed_step = target_step;
    return R3_OK;
}

static int r3_gw_prepare_step_material(R3GatewayState *st, uint16_t target_step, int32_t applied_q16)
{
    FieldElement a_field;
    const FieldElement *v_a;
    int rc = r3_gw_precompute_step(st, target_step);
    if (rc != R3_OK) { return rc; }
    v_a = (target_step == 1U) ? &st->v_total[2] : &st->next_v_total[2];
    (void)field_from_i64(&a_field, (int64_t)applied_q16);
    p255_sub(&st->f_a_next, &a_field, v_a);
    return R3_OK;
}

int r3_gw_s05_configure_initial(R3GatewayState *st, uint8_t warm_start,
                                const int32_t init_x_obs_q16[R3_NO], int32_t init_a0_q16)
{
    int rc;
    if (st == NULL || st->phase != R3_GW_S05_SEND_INIT) { return R3_ERR_ORDER; }
    st->warm_start = warm_start ? 1U : 0U;
    st->last_a_q16 = init_a0_q16;
    if (st->warm_start) {
        R3Stream sw;
        FieldElement x1[R3_NO], gx1[R3_NO];
        unsigned j;
        if (init_x_obs_q16 == NULL) { return R3_ERR_ARG; }
        st->last_d_q16[0] = init_x_obs_q16[0];
        st->last_d_q16[1] = init_x_obs_q16[1];
        if (r3_stream_init(&sw, st->key_p1, R3_DOM_WARM_INIT, 1U, 0U) != R3_OK) {
            r3_gw_abort(st, R3_ERR_STREAM);
            return R3_ERR_STREAM;
        }
        for (j = 0U; j < R3_NO; ++j) {
            if (r3_stream_field(&sw, &x1[j]) != R3_OK) {
                r3_gw_wipe(&sw, sizeof(sw));
                r3_gw_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
        }
        for (j = 0U; j < R3_NO; ++j) {
            if (r3_stream_field(&sw, &gx1[j]) != R3_OK) {
                r3_gw_wipe(&sw, sizeof(sw));
                r3_gw_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
        }
        for (j = 0U; j < R3_NO; ++j) {
            FieldElement xf, dxf;
            (void)field_from_i64(&xf, (int64_t)init_x_obs_q16[j]);
            p255_sub(&st->warm_x2[j], &xf, &x1[j]);
            (void)field_mul(&dxf, &st->delta, &xf);
            p255_sub(&st->warm_gx2[j], &dxf, &gx1[j]);
        }
        r3_gw_wipe(&sw, sizeof(sw));
    }
    rc = r3_gw_prepare_step_material(st, 1U, init_a0_q16);
    if (rc != R3_OK) { r3_gw_abort(st, (int8_t)rc); }
    return rc;
}

int r3_gw_init(R3GatewayState *st, uint16_t total_steps,
               const FieldElement *delta, const FieldElement *alpha,
               const int32_t L_q30[R3_NO][R3_NU],
               const uint8_t key_p1[32], const uint8_t key_p2[32], const uint8_t key_mask[32],
               uint8_t warm_start, const int32_t init_x_obs_q16[R3_NO], int32_t init_a0_q16)
{
    R3Stream s2;
    unsigned i;

    if (st == NULL || delta == NULL || alpha == NULL || L_q30 == NULL ||
        key_p1 == NULL || key_p2 == NULL || key_mask == NULL ||
        total_steps == 0U || !field_is_canonical(delta) || !field_is_canonical(alpha) ||
        r3_field_is_zero(delta) || r3_field_is_zero(alpha) ||
        memcmp(key_p1, key_p2, 32U) == 0) {
        return R3_ERR_ARG;
    }
    memset(st, 0, sizeof(*st));
    st->total_steps = total_steps;
    st->delta = *delta;
    st->alpha = *alpha;
    memcpy(st->L_q30, L_q30, sizeof(st->L_q30));
    memcpy(st->key_p1, key_p1, 32U);
    memcpy(st->key_p2, key_p2, 32U);
    memcpy(st->key_mask, key_mask, 32U);
    st->warm_start = warm_start ? 1U : 0U;
    st->last_a_q16 = init_a0_q16;
    if (st->warm_start && init_x_obs_q16 != NULL) {
        st->last_d_q16[0] = init_x_obs_q16[0];
        st->last_d_q16[1] = init_x_obs_q16[1];
    }

    /* Expand U_tilde = U_tilde_1 + U_tilde_2 (20 elements).
     * Keep st->stream open at Gamma^{U_tilde}_1[0] for Stage 0.1. */
    if (r3_stream_init(&st->stream, st->key_p1, R3_DOM_STAGE0, 1U, 0U) != R3_OK ||
        r3_stream_init(&s2, st->key_p2, R3_DOM_STAGE0, 2U, 0U) != R3_OK) {
        r3_gw_abort(st, R3_ERR_STREAM);
        return R3_ERR_STREAM;
    }
    for (i = 0U; i < R3_MAT_ELEMS; ++i) {
        FieldElement u1, u2;
        if (r3_stream_field(&st->stream, &u1) != R3_OK ||
            r3_stream_field(&s2, &u2) != R3_OK) {
            r3_gw_wipe(&s2, sizeof(s2));
            r3_gw_abort(st, R3_ERR_STREAM);
            return R3_ERR_STREAM;
        }
        p255_add(&st->u_tilde[i], &u1, &u2);
    }
    r3_gw_wipe(&s2, sizeof(s2));
    st->step = 0U;
    st->s0_frags_verified = 0U;
    st->phase = R3_GW_S0_SEND_GAMMA_U2;
    return R3_OK;
}

int r3_gw_s0_build_gamma_u2_frag(R3GatewayState *st, uint8_t frag_idx, uint8_t *out, size_t cap, size_t *out_len)
{
    FieldElement gu2[4];
    unsigned k, base;
    int rc;
    if (st == NULL || st->phase != R3_GW_S0_SEND_GAMMA_U2 ||
        frag_idx != st->s0_frags_verified || frag_idx >= 5U) {
        return R3_ERR_ORDER;
    }
    base = (unsigned)frag_idx * 4U;
    for (k = 0U; k < 4U; ++k) {
        FieldElement gu1, du;
        if (r3_stream_field(&st->stream, &gu1) != R3_OK) {
            r3_gw_abort(st, R3_ERR_STREAM);
            return R3_ERR_STREAM;
        }
        (void)field_mul(&du, &st->delta, &st->u_tilde[base + k]);
        p255_sub(&gu2[k], &du, &gu1);
    }
    rc = r3_frame_encode(out, cap, out_len, R3_MSG_S0_GAMMA_U2, 0U, 0U, frag_idx, 5U, gu2, 4U);
    if (rc == R3_OK) {
        st->tx_bytes += (uint32_t)(*out_len);
        ++st->s0_frags_verified;
        if (st->s0_frags_verified == 5U) {
            st->s0_frags_verified = 0U;
            st->phase = R3_GW_S0_RECV_SIGMA0;
        }
    }
    return rc;
}

int r3_gw_s0_recv_sigma0_pair(R3GatewayState *st, uint8_t frag_idx,
                              const uint8_t *p1_frame, size_t p1_len, int p1_present,
                              const uint8_t *p2_frame, size_t p2_len, int p2_present)
{
    R3Frame h1, h2;
    FieldElement v1[4], v2[4];
    size_t c1 = 0U, c2 = 0U;
    unsigned k;

    if (st == NULL || st->phase != R3_GW_S0_RECV_SIGMA0 ||
        frag_idx != st->s0_frags_verified || frag_idx >= 5U) {
        return R3_ERR_ORDER;
    }
    if (!p1_present || !p2_present || p1_frame == NULL || p2_frame == NULL) {
        r3_gw_abort(st, R3_ERR_MISSING_PEER);
        return R3_ERR_MISSING_PEER;
    }
    if (r3_frame_decode(&h1, v1, 4U, &c1, p1_frame, p1_len) != R3_OK ||
        r3_frame_decode(&h2, v2, 4U, &c2, p2_frame, p2_len) != R3_OK) {
        r3_gw_abort(st, R3_ERR_CRC);
        return R3_ERR_CRC;
    }
    st->rx_bytes += (uint32_t)(p1_len + p2_len);
    if ((h1.flags & (R3_FLAG_ABORT | R3_FLAG_MISSING_PEER)) != 0U ||
        (h2.flags & (R3_FLAG_ABORT | R3_FLAG_MISSING_PEER)) != 0U) {
        r3_gw_abort(st, R3_ERR_MISSING_PEER);
        return R3_ERR_MISSING_PEER;
    }
    if (h1.tag != R3_MSG_S0_SIGMA0 || h2.tag != R3_MSG_S0_SIGMA0 ||
        h1.step != 0U || h2.step != 0U ||
        h1.frag_idx != frag_idx || h2.frag_idx != frag_idx ||
        h1.frag_total != 5U || h2.frag_total != 5U || c1 != 4U || c2 != 4U) {
        r3_gw_abort(st, R3_ERR_FRAG);
        return R3_ERR_FRAG;
    }
    /* Gate 0: sigma_{0,1} + sigma_{0,2} == 0 (mod p) */
    for (k = 0U; k < 4U; ++k) {
        p255_add(&st->ver_sigma[k], &v1[k], &v2[k]);
        if (!r3_field_is_zero(&st->ver_sigma[k])) {
            r3_gw_abort(st, R3_ERR_GATE0);
            return R3_ERR_GATE0;
        }
    }
    ++st->s0_frags_verified;
    if (st->s0_frags_verified == 5U) {
        int rc;
        /* Gate 0 PASSED: prepare Stage 0.5 (step 1 material + warm state if enabled). */
        if (st->warm_start) {
            R3Stream sw;
            FieldElement x1[R3_NO], gx1[R3_NO];
            unsigned j;
            if (r3_stream_init(&sw, st->key_p1, R3_DOM_WARM_INIT, 1U, 0U) != R3_OK) {
                r3_gw_abort(st, R3_ERR_STREAM);
                return R3_ERR_STREAM;
            }
            for (j = 0U; j < R3_NO; ++j) {
                if (r3_stream_field(&sw, &x1[j]) != R3_OK) {
                    r3_gw_abort(st, R3_ERR_STREAM);
                    return R3_ERR_STREAM;
                }
            }
            for (j = 0U; j < R3_NO; ++j) {
                if (r3_stream_field(&sw, &gx1[j]) != R3_OK) {
                    r3_gw_abort(st, R3_ERR_STREAM);
                    return R3_ERR_STREAM;
                }
            }
            for (j = 0U; j < R3_NO; ++j) {
                FieldElement xf, dxf;
                (void)field_from_i64(&xf, (int64_t)st->last_d_q16[j]);
                p255_sub(&st->warm_x2[j], &xf, &x1[j]);
                (void)field_mul(&dxf, &st->delta, &xf);
                p255_sub(&st->warm_gx2[j], &dxf, &gx1[j]);
            }
            r3_gw_wipe(&sw, sizeof(sw));
        }
        rc = r3_gw_prepare_step_material(st, 1U, st->last_a_q16);
        if (rc != R3_OK) { r3_gw_abort(st, (int8_t)rc); return rc; }
        st->step = 1U;
        st->phase = R3_GW_S05_SEND_INIT;
    }
    return R3_OK;
}

int r3_gw_s05_build_p1_init(R3GatewayState *st, uint8_t *out, size_t cap, size_t *out_len)
{
    uint8_t flags;
    int rc;
    if (st == NULL || st->phase != R3_GW_S05_SEND_INIT) { return R3_ERR_ORDER; }
    flags = st->warm_start ? R3_FLAG_WARM_START : 0U;
    rc = r3_frame_encode(out, cap, out_len, R3_MSG_S05_INIT, flags, 1U, 0U, 1U, &st->f_a_next, 1U);
    if (rc == R3_OK) { st->tx_bytes += (uint32_t)(*out_len); }
    return rc;
}

int r3_gw_s05_build_p2_init(R3GatewayState *st, uint8_t *out, size_t cap, size_t *out_len)
{
    uint8_t flags;
    int rc;
    if (st == NULL || st->phase != R3_GW_S05_SEND_INIT) { return R3_ERR_ORDER; }
    flags = st->warm_start ? R3_FLAG_WARM_START : 0U;
    rc = r3_frame_encode(out, cap, out_len, R3_MSG_S05_INIT, flags, 1U, 0U, 1U, &st->f_a_next, 1U);
    if (rc == R3_OK) { st->tx_bytes += (uint32_t)(*out_len); }
    return rc;
}

int r3_gw_s05_build_p2_warm(R3GatewayState *st, uint8_t *out, size_t cap, size_t *out_len)
{
    FieldElement elems[4];
    int rc;
    if (st == NULL || st->phase != R3_GW_S05_SEND_INIT || !st->warm_start) { return R3_ERR_ORDER; }
    elems[0] = st->warm_x2[0];
    elems[1] = st->warm_x2[1];
    elems[2] = st->warm_gx2[0];
    elems[3] = st->warm_gx2[1];
    rc = r3_frame_encode(out, cap, out_len, R3_MSG_S05_WARM_STATE, R3_FLAG_WARM_START,
                         1U, 0U, 1U, elems, 4U);
    if (rc == R3_OK) { st->tx_bytes += (uint32_t)(*out_len); }
    return rc;
}

int r3_gw_build_prep_frag(R3GatewayState *st, uint16_t target_step, uint8_t frag_idx,
                          uint8_t *out, size_t cap, size_t *out_len)
{
    uint8_t frag_total;
    unsigned total_elems, base, cnt;
    int rc;

    if (st == NULL) { return R3_ERR_ARG; }
    if (st->phase == R3_GW_S05_SEND_INIT) {
        if (target_step != 1U) { return R3_ERR_STEP; }
    } else if (st->phase == R3_GW_R6_SEND_FB) {
        if (target_step != (uint16_t)(st->step + 1U)) { return R3_ERR_STEP; }
    } else {
        return R3_ERR_ORDER;
    }
    frag_total = r3_gw_prep_frags(target_step, st->total_steps);
    if (frag_idx >= frag_total) { return R3_ERR_FRAG; }
    total_elems = r3_gw_prep_elems(target_step, st->total_steps);
    base = (unsigned)frag_idx * R3_MAX_FRAG_ELEMS;
    cnt = total_elems - base;
    if (cnt > R3_MAX_FRAG_ELEMS) { cnt = R3_MAX_FRAG_ELEMS; }

    rc = r3_frame_encode(out, cap, out_len, R3_MSG_PREP,
                         target_step == st->total_steps ? R3_FLAG_FINAL_STEP : 0U,
                         target_step, frag_idx, frag_total, &st->prep_p2[base], cnt);
    if (rc == R3_OK) {
        st->tx_bytes += (uint32_t)(*out_len);
        if ((uint8_t)(frag_idx + 1U) == frag_total) {
            if (st->phase == R3_GW_R6_SEND_FB) {
                memcpy(st->v_total, st->next_v_total, sizeof(st->v_total));
                ++st->step;
            }
            st->phase = R3_GW_R2_RECV_SIGMAF;
        }
    }
    return rc;
}

int r3_gw_r2_verify_gate1(R3GatewayState *st,
                          const uint8_t *p1_frame, size_t p1_len, int p1_present,
                          const uint8_t *p2_frame, size_t p2_len, int p2_present)
{
    R3Frame h1, h2;
    FieldElement v1[R3_NO], v2[R3_NO];
    size_t c1 = 0U, c2 = 0U;
    unsigned j;

    if (st == NULL || st->phase != R3_GW_R2_RECV_SIGMAF) { return R3_ERR_ORDER; }
    if (!p1_present || !p2_present || p1_frame == NULL || p2_frame == NULL) {
        r3_gw_abort(st, R3_ERR_MISSING_PEER);
        return R3_ERR_MISSING_PEER;
    }
    if (r3_frame_decode(&h1, v1, R3_NO, &c1, p1_frame, p1_len) != R3_OK ||
        r3_frame_decode(&h2, v2, R3_NO, &c2, p2_frame, p2_len) != R3_OK) {
        r3_gw_abort(st, R3_ERR_CRC);
        return R3_ERR_CRC;
    }
    st->rx_bytes += (uint32_t)(p1_len + p2_len);
    if ((h1.flags & (R3_FLAG_ABORT | R3_FLAG_MISSING_PEER)) != 0U ||
        (h2.flags & (R3_FLAG_ABORT | R3_FLAG_MISSING_PEER)) != 0U) {
        r3_gw_abort(st, R3_ERR_MISSING_PEER);
        return R3_ERR_MISSING_PEER;
    }
    if (h1.tag != R3_MSG_R2_SIGMAF || h2.tag != R3_MSG_R2_SIGMAF ||
        h1.step != st->step || h2.step != st->step ||
        h1.frag_idx != 0U || h2.frag_idx != 0U ||
        h1.frag_total != 1U || h2.frag_total != 1U ||
        c1 != R3_NO || c2 != R3_NO) {
        r3_gw_abort(st, R3_ERR_TAG);
        return R3_ERR_TAG;
    }
    /* Gate 1: sigma_{k,1}^F + sigma_{k,2}^F == 0 (mod p) */
    for (j = 0U; j < R3_NO; ++j) {
        p255_add(&st->ver_sigma[j], &v1[j], &v2[j]);
        if (!r3_field_is_zero(&st->ver_sigma[j])) {
            r3_gw_abort(st, R3_ERR_GATE1);
            return R3_ERR_GATE1;
        }
    }
    st->phase = R3_GW_R3_SEND_FM;
    return R3_OK;
}

int r3_gw_r3_build_fm(R3GatewayState *st, const int32_t m_q16[R3_NM],
                      uint8_t *out, size_t cap, size_t *out_len)
{
    FieldElement fm[R3_NM];
    unsigned j;
    int rc;
    if (st == NULL || m_q16 == NULL || st->phase != R3_GW_R3_SEND_FM) { return R3_ERR_ORDER; }
    for (j = 0U; j < R3_NM; ++j) {
        FieldElement mf;
        (void)field_from_i64(&mf, (int64_t)m_q16[j]);
        p255_sub(&fm[j], &mf, &st->v_total[R3_NX + j]);
    }
    rc = r3_frame_encode(out, cap, out_len, R3_MSG_R3_FM, 0U, st->step, 0U, 1U, fm, R3_NM);
    if (rc == R3_OK) {
        /* Broadcast to both P1 and P2: caller sends the same frame on both links. */
        st->tx_bytes += (uint32_t)(2U * (*out_len));
        st->phase = R3_GW_R5_RECV_VERIFY;
    }
    return rc;
}

int r3_gw_r5_verify_gate2(R3GatewayState *st,
                          const uint8_t *p1_frame, size_t p1_len, int p1_present,
                          const uint8_t *p2_frame, size_t p2_len, int p2_present,
                          int64_t *out_u_q32)
{
    R3Frame h1, h2;
    FieldElement v1[4], v2[4], expected_t, diff_t;
    size_t c1 = 0U, c2 = 0U;
    int is_final;
    int64_t u_q32 = 0;

    if (st == NULL || out_u_q32 == NULL || st->phase != R3_GW_R5_RECV_VERIFY) { return R3_ERR_ORDER; }
    if (!p1_present || !p2_present || p1_frame == NULL || p2_frame == NULL) {
        r3_gw_abort(st, R3_ERR_MISSING_PEER);
        return R3_ERR_MISSING_PEER;
    }
    if (r3_frame_decode(&h1, v1, 4U, &c1, p1_frame, p1_len) != R3_OK ||
        r3_frame_decode(&h2, v2, 4U, &c2, p2_frame, p2_len) != R3_OK) {
        r3_gw_abort(st, R3_ERR_CRC);
        return R3_ERR_CRC;
    }
    st->rx_bytes += (uint32_t)(p1_len + p2_len);
    if ((h1.flags & (R3_FLAG_ABORT | R3_FLAG_MISSING_PEER)) != 0U ||
        (h2.flags & (R3_FLAG_ABORT | R3_FLAG_MISSING_PEER)) != 0U) {
        r3_gw_abort(st, R3_ERR_MISSING_PEER);
        return R3_ERR_MISSING_PEER;
    }
    if (h1.tag != R3_MSG_R5_VERIFY || h2.tag != R3_MSG_R5_VERIFY ||
        h1.step != st->step || h2.step != st->step ||
        h1.frag_idx != 0U || h2.frag_idx != 0U ||
        h1.frag_total != 1U || h2.frag_total != 1U) {
        r3_gw_abort(st, R3_ERR_TAG);
        return R3_ERR_TAG;
    }

    is_final = (st->step == st->total_steps);
    if (!is_final) {
        unsigned j;
        if (c1 != 4U || c2 != 4U ||
            (h1.flags & R3_FLAG_FINAL_STEP) != 0U || (h2.flags & R3_FLAG_FINAL_STEP) != 0U) {
            r3_gw_abort(st, R3_ERR_FRAG);
            return R3_ERR_FRAG;
        }
        /* Gate 2a: sigma_{k,1}^O + sigma_{k,2}^O == 0 (mod p) */
        for (j = 0U; j < R3_NO; ++j) {
            p255_add(&st->ver_sigma[j], &v1[j], &v2[j]);
            if (!r3_field_is_zero(&st->ver_sigma[j])) {
                r3_gw_abort(st, R3_ERR_GATE2_MAC);
                return R3_ERR_GATE2_MAC;
            }
        }
        p255_add(&st->ver_u, &v1[2], &v2[2]);
        p255_add(&st->ver_t, &v1[3], &v2[3]);
    } else {
        if (c1 != 2U || c2 != 2U ||
            (h1.flags & R3_FLAG_FINAL_STEP) == 0U || (h2.flags & R3_FLAG_FINAL_STEP) == 0U) {
            r3_gw_abort(st, R3_ERR_FRAG);
            return R3_ERR_FRAG;
        }
        p255_add(&st->ver_u, &v1[0], &v2[0]);
        p255_add(&st->ver_t, &v1[1], &v2[1]);
    }

    /* Gate 2b: t_hat == alpha * u_hat (mod p) */
    (void)field_mul(&expected_t, &st->alpha, &st->ver_u);
    p255_sub(&diff_t, &st->ver_t, &expected_t);
    if (!r3_field_is_zero(&diff_t)) {
        r3_gw_abort(st, R3_ERR_GATE2_ALPHA);
        return R3_ERR_GATE2_ALPHA;
    }

    /* Center decode u_k = center_p(u_hat) ONLY after Gate 2 passes! */
    if (field_to_i64(&u_q32, &st->ver_u) != FIELD_OK) {
        r3_gw_abort(st, R3_ERR_RANGE);
        return R3_ERR_RANGE;
    }
    st->last_u_q32 = u_q32;
    *out_u_q32 = u_q32;
    ++st->delivered_commands;
    st->phase = is_final ? R3_GW_DONE : R3_GW_R6_SEND_FB;
    return R3_OK;
}

int r3_gw_r6_prepare_feedback(R3GatewayState *st, int64_t a_q32)
{
    int64_t a_vec[R3_NU], u_vec[R3_NU];
    int32_t d_q16[R3_NO], a_q16 = 0;
    FieldElement d1[R3_NO], gd1[R3_NO];
    unsigned j;
    int rc;

    if (st == NULL || st->phase != R3_GW_R6_SEND_FB || st->step >= st->total_steps) {
        return R3_ERR_ORDER;
    }
    a_vec[0] = a_q32;
    u_vec[0] = st->last_u_q32;
    rc = r3_compute_feedback_q16(d_q16, (const int32_t (*)[R3_NU])st->L_q30, a_vec, u_vec);
    if (rc != R3_OK) { r3_gw_abort(st, (int8_t)rc); return rc; }
    rc = r3_round_q32_to_q16(a_q32, &a_q16);
    if (rc != R3_OK) { r3_gw_abort(st, (int8_t)rc); return rc; }

    /* Compute P2 feedback shares against P1's pre-shared R3_DOM_STEP_FB stream. */
    if (r3_stream_init(&st->stream, st->key_p1, R3_DOM_STEP_FB, 1U, st->step) != R3_OK) {
        r3_gw_abort(st, R3_ERR_STREAM);
        return R3_ERR_STREAM;
    }
    for (j = 0U; j < R3_NO; ++j) {
        if (r3_stream_field(&st->stream, &d1[j]) != R3_OK) {
            r3_gw_abort(st, R3_ERR_STREAM);
            return R3_ERR_STREAM;
        }
    }
    for (j = 0U; j < R3_NO; ++j) {
        if (r3_stream_field(&st->stream, &gd1[j]) != R3_OK) {
            r3_gw_abort(st, R3_ERR_STREAM);
            return R3_ERR_STREAM;
        }
    }
    for (j = 0U; j < R3_NO; ++j) {
        FieldElement df, ddf;
        (void)field_from_i64(&df, (int64_t)d_q16[j]);
        p255_sub(&st->fb_d2[j], &df, &d1[j]);
        (void)field_mul(&ddf, &st->delta, &df);
        p255_sub(&st->fb_gd2[j], &ddf, &gd1[j]);
    }

    st->last_a_q32 = a_q32;
    st->last_a_q16 = a_q16;
    st->last_d_q16[0] = d_q16[0];
    st->last_d_q16[1] = d_q16[1];

    rc = r3_gw_prepare_step_material(st, (uint16_t)(st->step + 1U), a_q16);
    if (rc != R3_OK) { r3_gw_abort(st, (int8_t)rc); return rc; }
    return R3_OK;
}

int r3_gw_r6_build_p1(R3GatewayState *st, uint8_t *out, size_t cap, size_t *out_len)
{
    int rc;
    if (st == NULL || st->phase != R3_GW_R6_SEND_FB) { return R3_ERR_ORDER; }
    rc = r3_frame_encode(out, cap, out_len, R3_MSG_R6_P1, 0U, st->step, 0U, 1U, &st->f_a_next, 1U);
    if (rc == R3_OK) { st->tx_bytes += (uint32_t)(*out_len); }
    return rc;
}

int r3_gw_r6_build_p2_fb(R3GatewayState *st, uint8_t *out, size_t cap, size_t *out_len)
{
    FieldElement elems[4];
    int rc;
    if (st == NULL || st->phase != R3_GW_R6_SEND_FB) { return R3_ERR_ORDER; }
    elems[0] = st->fb_d2[0];
    elems[1] = st->fb_d2[1];
    elems[2] = st->fb_gd2[0];
    elems[3] = st->fb_gd2[1];
    rc = r3_frame_encode(out, cap, out_len, R3_MSG_R6_P2_FB, 0U, st->step, 0U, 1U, elems, 4U);
    if (rc == R3_OK) { st->tx_bytes += (uint32_t)(*out_len); }
    return rc;
}

int r3_gw_r6_build_p2_fa(R3GatewayState *st, uint8_t *out, size_t cap, size_t *out_len)
{
    int rc;
    if (st == NULL || st->phase != R3_GW_R6_SEND_FB) { return R3_ERR_ORDER; }
    rc = r3_frame_encode(out, cap, out_len, R3_MSG_R6_P2_FA, 0U, st->step, 0U, 1U, &st->f_a_next, 1U);
    if (rc == R3_OK) { st->tx_bytes += (uint32_t)(*out_len); }
    return rc;
}

int r3_gw_build_control_msg(R3GatewayState *st, uint8_t tag, uint8_t *out, size_t cap, size_t *out_len)
{
    uint8_t flags = (tag == R3_MSG_ABORT) ? R3_FLAG_ABORT : 0U;
    uint16_t step = st != NULL ? st->step : 0U;
    int rc;
    if (tag != R3_MSG_ABORT && tag != R3_MSG_DONE) { return R3_ERR_ARG; }
    rc = r3_frame_encode(out, cap, out_len, tag, flags, step, 0U, 1U, NULL, 0U);
    if (rc == R3_OK && st != NULL) { st->tx_bytes += (uint32_t)(2U * (*out_len)); }
    return rc;
}
