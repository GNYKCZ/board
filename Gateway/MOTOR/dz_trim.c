/* Last modified: 2026-11-09 20:44:00 UTC+8. */
#include "dz_trim.h"

static int32_t absolute(int32_t value) { return value < 0 ? -value : value; }

static int64_t lift_q32(int64_t request, int direction)
{
    int64_t magnitude = request < 0 ? -request : request;
    int64_t breakaway = DZ_TRIM_Q32(direction > 0 ? DZ_TRIM_BREAKAWAY_POS_MV
                                                  : DZ_TRIM_BREAKAWAY_NEG_MV);
    int64_t lift = breakaway - magnitude;
    int64_t cap = DZ_TRIM_Q32(DZ_TRIM_MAX_MV);
    if (lift > cap) { lift = cap; }
    return lift > 0 ? lift : 0;
}

void DzTrimReset(DzTrimState *state)
{
    unsigned i;
    if (state == 0) { return; }
    for (i = 0U; i < 4U; ++i) { state->positions[i] = 0; }
    state->attempt_position = 0;
    state->dwell = state->active = state->cooldown = state->attempts = 0U;
    state->bursts = state->active_steps = 0U;
    state->last_mv = 0;
    state->started = 0U;
}

int64_t DzTrimUpdate(DzTrimState *state, int32_t position, int32_t angle, int64_t request)
{
    int32_t quiet = 0;
    int64_t trim = 0;
    int moved, direction;
    uint32_t ae;
    unsigned i;
    if (state == 0) { return 0; }
    ae = (uint32_t)(position < 0 ? -(int64_t)position : position);
    if (!state->started) {
        for (i = 0U; i < 4U; ++i) { state->positions[i] = position; }
        state->started = 1U;
    }
    for (i = 0U; i < 4U; ++i) {
        int32_t difference = absolute(position - state->positions[i]);
        if (difference > quiet) { quiet = difference; }
    }
    moved = absolute(position - state->positions[3]) >= DZ_TRIM_MOVED_Q16 ? 1 : 0;
    direction = request < 0 ? -1 : 1;
    if (state->active) {
        int64_t lift = lift_q32(request, direction);
        int leaves = ae < DZ_TRIM_EXIT_Q16 || ae > DZ_TRIM_LIMIT_Q16 ||
            absolute(angle) > DZ_TRIM_ANGLE_Q16 || lift == 0;
        if (moved) {
            /* The cart answered: hand control back before it travels further. */
            state->active = 0U;
            state->cooldown = DZ_TRIM_COOLDOWN;
            state->attempts = 0U;
        } else if (leaves) {
            state->active = 0U;
            state->cooldown = DZ_TRIM_COOLDOWN;
            if (ae > (uint32_t)(state->attempt_position - DZ_TRIM_PROGRESS_Q16)) {
                ++state->attempts;
            }
        } else {
            trim = (int64_t)direction * lift;
            --state->active;
            if (!state->active) {
                state->cooldown = DZ_TRIM_COOLDOWN;
                if (ae > (uint32_t)(state->attempt_position - DZ_TRIM_PROGRESS_Q16)) {
                    ++state->attempts;
                }
            }
        }
    } else if (state->cooldown) {
        --state->cooldown;
    } else {
        int64_t lift = lift_q32(request, direction);
        int inside = ae >= DZ_TRIM_ENTER_Q16 && ae <= DZ_TRIM_LIMIT_Q16 &&
            absolute(angle) <= DZ_TRIM_ANGLE_Q16 &&
            quiet <= DZ_TRIM_QUIET_Q16 && lift != 0 &&
            state->attempts < DZ_TRIM_ATTEMPTS;
        if (inside) {
            if (++state->dwell >= DZ_TRIM_DWELL) {
                state->dwell = 0U;
                state->active = DZ_TRIM_PULSE - 1U;
                state->attempt_position = (int32_t)ae;
                ++state->bursts;
                trim = (int64_t)direction * lift;
                if (!state->active) {
                    /* A one-sample burst is complete on its trigger sample. */
                    state->cooldown = DZ_TRIM_COOLDOWN;
                    ++state->attempts;
                }
            }
        } else {
            state->dwell = 0U;
            if (ae < DZ_TRIM_EXIT_Q16) {
                state->attempts = 0U;
            } else if (state->attempts >= DZ_TRIM_ATTEMPTS &&
                       absolute((int32_t)ae - state->attempt_position) >= DZ_TRIM_UNLOCK_Q16) {
                state->attempts = 0U;
            }
        }
    }
    state->positions[0] = state->positions[1];
    state->positions[1] = state->positions[2];
    state->positions[2] = state->positions[3];
    state->positions[3] = position;
    if (trim) { ++state->active_steps; }
    state->last_mv = (int16_t)(trim * 1000 / (INT64_C(1) << 32));
    return trim;
}
