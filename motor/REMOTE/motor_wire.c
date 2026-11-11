/* Last modified: 2026-11-07 17:43:12 UTC+8. */
#include "motor_remote.h"
#include <string.h>

#if THREE_BOARD_IP570_DRIVE
int32_t MrDrivePwm(int64_t request, uint32_t supply_mv)
{
    int32_t pwm;
    if (request > MR_DRIVE_VOLTAGE_Q32) { request = MR_DRIVE_VOLTAGE_Q32; }
    if (request < -MR_DRIVE_VOLTAGE_Q32) { request = -MR_DRIVE_VOLTAGE_Q32; }
    pwm = (int32_t)(request * INT64_C(7200000) / ((int64_t)supply_mv << 32));
    if (pwm > MR_DRIVE_PWM_MAX) { return MR_DRIVE_PWM_MAX; }
    if (pwm < -MR_DRIVE_PWM_MAX) { return -MR_DRIVE_PWM_MAX; }
    return pwm;
}
#endif

#if THREE_BOARD_IP570_DRIVE && defined(MR_MOTION_FF_LIMIT_MV)
int32_t MrMotionFeedforwardMv(int32_t travel_q16, int64_t request_q32, int32_t previous_mv)
{
    /* tanh(v / 20 mm/s), with 60 ms encoder travel and Q15 interpolation. */
    static const uint16_t tanh_q15[17] = {0, 8025, 15143, 20813, 24956, 27797, 29660, 30847, 31589, 32048, 32329, 32501, 32606, 32670, 32708, 32732, 32746};
    uint32_t distance = (uint32_t)(travel_q16 < 0 ? -(int64_t)travel_q16 : travel_q16);
    uint32_t speed_weight = 32768U;
    int32_t request_mv = (int32_t)((request_q32 < 0 ? -request_q32 : request_q32) *
                                  1000 / INT64_C(4294967296));
    int32_t target = 0;
    if (distance < 315U) {
        /* 0.25 * 0.020 m/s * 0.060 s = 19.6608 position Q16 counts. */
        uint32_t index_q8 = distance * 2560000U / 196608U;
        uint32_t index = index_q8 >> 8;
        speed_weight = tanh_q15[index] +
                       (tanh_q15[index + 1U] - tanh_q15[index]) * (index_q8 & 255U) / 256U;
    }
    if (request_mv > 500) {
        uint32_t t = request_mv >= 2000 ? 32768U : (uint32_t)(request_mv - 500) * 32768U / 1500U;
        uint32_t weight = ((t * t) >> 15) * (98304U - 2U * t) >> 15;
        target = (int32_t)(((MR_MOTION_FF_LIMIT_MV * speed_weight >> 15) * weight) >> 15);
        if (travel_q16 < 0) { target = -target; }
    }
    if (target > previous_mv + 150) { return previous_mv + 150; }
    if (target < previous_mv - 150) { return previous_mv - 150; }
    return target;
}
#endif

#if MR_LOW_SPEED_COMP
int16_t MrLowSpeedTrim(MrLowSpeedState *state, int32_t position, int32_t angle, int64_t request)
{
    enum { ENTER_Q16=787, EXIT_Q16=655, ANGLE_ENTER=686, ANGLE_EXIT=1143,
           SLOW=26, MOVING=79, PROGRESS_Q16=66, DWELL=50, PULSE=8, COOLDOWN=20,
           RAMP_Q14=3277, TARGET_12=23757, TARGET_15=24576, TARGET_20=26214 };
    int64_t distance=position, slow_delta=(int64_t)position-state->positions[state->next];
    int64_t fast_delta=(int64_t)position-state->positions[(state->next+2U)%4U];
    int direction=request<0?-1:1;
    int64_t magnitude=request*direction;
    int32_t target=TARGET_20, headroom, trim;
    int quiet, same=direction==state->direction;

    if (distance<0) { distance=-distance; }
    if (slow_delta<0) { slow_delta=-slow_delta; }
    if (fast_delta<0) { fast_delta=-fast_delta; }
    fast_delta*=2;
    if (fast_delta>slow_delta) { slow_delta=fast_delta; }
    quiet=state->samples>=4U && slow_delta<=SLOW;
    if (state->samples<4U) { ++state->samples; }
    state->positions[state->next]=position;
    state->next=(state->next+1U)%4U;
    state->direction=direction;
    if (state->cooldown) { --state->cooldown; }

    if (!state->active) {
        if (distance<=EXIT_Q16 || distance+PROGRESS_Q16<=state->attempt_position) { state->attempts=0; }
        if (!quiet || distance<ENTER_Q16 || angle< -ANGLE_ENTER || angle>ANGLE_ENTER ||
            magnitude<(INT64_C(1)<<30) || !same || state->cooldown || state->attempts>=2U) {
            state->dwell=0;
            return 0;
        }
        if (state->dwell<DWELL) { ++state->dwell; }
        if (state->dwell<DWELL) { return 0; }
    } else if (distance<=EXIT_Q16 || angle<=-ANGLE_EXIT || angle>=ANGLE_EXIT ||
               slow_delta>=MOVING || !same || magnitude<(INT64_C(1)<<30) || state->active>=PULSE) {
        state->active=state->dwell=0;
        state->ramp_q14=0;
        state->cooldown=COOLDOWN;
        return 0;
    }

    /* Interpolate the actuator target at 12, 15 and 20 mm. */
    if (distance<983) {
        int32_t above=distance>ENTER_Q16?(int32_t)distance-ENTER_Q16:0;
        target=TARGET_12+(TARGET_15-TARGET_12)*above/(983-ENTER_Q16);
    } else if (distance<1311) {
        target=TARGET_15+(TARGET_20-TARGET_15)*((int32_t)distance-983)/(1311-983);
    }
    headroom=target-(int32_t)((magnitude+MR_TRIM_Q32_SCALE-1)/MR_TRIM_Q32_SCALE);
    if (!state->active) {
        if (headroom<=0) { return 0; }
        state->attempt_position=(int32_t)distance;
        ++state->attempts;
    }
    ++state->active;
    trim=state->ramp_q14+RAMP_Q14;
    if (trim>MR_LOW_SPEED_TRIM_MAX_Q14) { trim=MR_LOW_SPEED_TRIM_MAX_Q14; }
    if (trim>headroom) { trim=headroom>0?headroom:0; }
    if (slow_delta>SLOW) { trim=trim*(int32_t)(MOVING-slow_delta)/(MOVING-SLOW); }
    state->ramp_q14=trim;
    return (int16_t)(direction*trim);
}
#endif

static uint32_t frame_profile_version(uint32_t profile)
{
    return profile==MR_IP570_DRIVE_PROFILE || profile==MR_IP570_LOW_SPEED_PROFILE ||
           profile==MR_IP570_BDF2_PROFILE || profile==MR_IP570_VENDOR_MATCH_PROFILE ||
           profile==MR_IP570_REQUEST_ONLY_PROFILE || profile==MR_IP570_OBSERVER_24_PROFILE ||
           profile==MR_IP570_M_NETDRIVE_PROFILE ? 2U : 1U;
}

void MrPut32(uint8_t *p, uint32_t v)
{
    unsigned i;
    for (i=0; i<4; ++i) { p[i]=(uint8_t)(v>>(8*i)); }
}
void MrPut64(uint8_t *p, uint64_t v)
{
    unsigned i;
    for (i=0; i<8; ++i) { p[i]=(uint8_t)(v>>(8*i)); }
}
uint32_t MrGet32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1]<<8 |
           (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24;
}
uint64_t MrGet64(const uint8_t *p)
{
    return (uint64_t)MrGet32(p) | (uint64_t)MrGet32(p+4)<<32;
}
uint32_t MrCrc(const uint8_t *data, uint32_t length)
{
    uint32_t c=0xffffffffU;
    unsigned j;
    while (length--) {
        c ^= *data++;
        for (j=0; j<8; ++j) {
            c=(c>>1) ^ ((0U-(c&1U))&0xedb88320U);
        }
    }
    return c^0xffffffffU;
}
void MrFrameProfile(uint8_t *frame, uint8_t type, uint64_t session, uint64_t step, uint32_t profile)
{
    memset(frame,0,MR_FRAME_BYTES);
    frame[0]='M'; frame[1]='G'; frame[2]=2; frame[3]=type;
    MrPut32(frame+4,MR_FRAME_BYTES);
    MrPut64(frame+8,session);
    MrPut64(frame+16,step);
    MrPut32(frame+24,profile);
    MrPut32(frame+28,frame_profile_version(profile));
}
int MrValidProfile(const uint8_t *frame, uint8_t type, uint64_t session, uint64_t step, uint32_t profile)
{
    return frame[0]=='M' && frame[1]=='G' && frame[2]==2 &&
        frame[3]==type && MrGet32(frame+4)==MR_FRAME_BYTES &&
        MrGet64(frame+8)==session && MrGet64(frame+16)==step &&
        MrGet32(frame+24)==profile && MrGet32(frame+28)==frame_profile_version(profile) &&
        MrGet32(frame+60)==MrCrc(frame,60);
}

void MrFrame(uint8_t *frame, uint8_t type, uint64_t session, uint64_t step)
{
    MrFrameProfile(frame,type,session,step,MR_PROFILE);
}
int MrValid(const uint8_t *frame, uint8_t type, uint64_t session, uint64_t step)
{
    return MrValidProfile(frame,type,session,step,MR_PROFILE);
}
