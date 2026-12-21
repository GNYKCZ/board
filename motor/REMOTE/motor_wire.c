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
static void motion_off(MrMotionFfState *s)
{
    s->previous_mv=0; s->direction=s->candidate=0; s->confirmed=0;
}
void MrMotionFfReset(MrMotionFfState *s)
{
    if (s) { memset(s,0,sizeof(*s)); }
}
int32_t MrMotionFeedforwardUpdate(MrMotionFfState *s, int32_t position_counts,
                                  uint64_t step, int64_t request_q32, uint32_t supply_mv)
{
    static const uint16_t tanh_q15[17] = {0,8025,15143,20813,24956,27797,29660,30847,31589,32048,32329,32501,32606,32670,32708,32732,32746};
    const int64_t scale=INT64_C(4294967296);
    int32_t d20=0,d60=0,sign,request_mv,target,available,headroom;
    int64_t magnitude;
    uint32_t distance,speed_weight=32768U,t,weight;
    if (!s) { return 0; }
    if (supply_mv<7000U || supply_mv>14000U || position_counts< -65535 || position_counts>65535 ||
        request_q32< -MR_U_LIMIT_Q32 || request_q32>MR_U_LIMIT_Q32) {
        MrMotionFfReset(s); return 0;
    }
    if (s->samples && (s->last_step==UINT64_MAX || step!=s->last_step+1U)) {
        MrMotionFfReset(s);
    }
    if (s->samples) { d20=position_counts-s->positions[(unsigned)((step+3U)&3U)]; }
    if (s->samples>=MR_MOTION_FF_SPEED_WINDOW) {
        int32_t delta=position_counts-s->positions[(unsigned)((step+4U-MR_MOTION_FF_SPEED_WINDOW)&3U)];
        /* Express the displacement in 60ms-equivalent counts to preserve speed thresholds. */
        d60=delta*3/MR_MOTION_FF_SPEED_WINDOW;
    }
    s->positions[(unsigned)(step&3U)]=position_counts; s->last_step=step;
    if (s->samples<4U) { ++s->samples; }
    if (d20==0) {
        if (s->zero_samples<MR_MOTION_FF_ZERO_SAMPLES) { ++s->zero_samples; }
    } else { s->zero_samples=0; }
    magnitude=request_q32<0?-request_q32:request_q32;
    sign=request_q32>0?1:-1;
    distance=(uint32_t)(d60<0?-d60:d60);
    if (s->samples<MR_MOTION_FF_SPEED_WINDOW+1U || magnitude<=MR_MOTION_FF_OFF_MV*scale/1000 ||
        distance<=MR_MOTION_FF_OFF_COUNTS || s->zero_samples>=MR_MOTION_FF_ZERO_SAMPLES) {
        motion_off(s); return 0;
    }
    if (s->direction) {
        if (sign!=s->direction || d20*s->direction<0 || d60*s->direction<0) {
            motion_off(s); return 0;
        }
    } else {
        if (magnitude<MR_MOTION_FF_ON_MV*scale/1000 || distance<MR_MOTION_FF_ON_COUNTS ||
            d20*sign<=0 || d60*sign<=0) { motion_off(s); return 0; }
        if (s->candidate!=sign) { s->candidate=(int8_t)sign; s->confirmed=0; }
        if (++s->confirmed<MR_MOTION_FF_CONFIRM) { return 0; }
        s->direction=(int8_t)sign;
    }
    /* Same 60ms tanh curve, now with confirmed direction and fast withdrawal. */
    distance=(uint32_t)(((int64_t)distance*MR_POSITION_Q16_NUMERATOR+500000)/1000000);
    if (distance<315U) {
        uint32_t index_q8=distance*2560000U/196608U,index=index_q8>>8;
        speed_weight=tanh_q15[index]+((tanh_q15[index+1U]-tanh_q15[index])*(index_q8&255U)/256U);
    }
    request_mv=(int32_t)(magnitude*1000/scale);
    t=request_mv>=2000?32768U:(uint32_t)(request_mv-500)*32768U/1500U;
    weight=((t*t)>>15)*(98304U-2U*t)>>15;
    target=(int32_t)(((MR_MOTION_FF_LIMIT_MV*speed_weight>>15)*weight)>>15);
    available=(int32_t)(supply_mv*MR_DRIVE_PWM_MAX/7200U);
    if (available>12000) { available=12000; }
    headroom=(int32_t)((((int64_t)available*scale/1000)-magnitude)*1000/scale);
    if (headroom<=0) { s->previous_mv=0; return 0; }
    if (target>headroom) { target=headroom; }
    {
        int32_t previous=s->previous_mv<0?-s->previous_mv:s->previous_mv;
        if (target>previous+(int32_t)MR_MOTION_FF_RISE_MV) {
            target=previous+(int32_t)MR_MOTION_FF_RISE_MV;
        }
    }
    s->previous_mv=s->direction*target;
    return s->previous_mv;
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
#if IP570_SCHEDULE_REPLAY || LIVE52_BENCH || LIVE52_RETRY
    if (profile==MR_WIRE_PROFILE) { return 2U; }
#endif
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
    /* Reflected CRC-32, four bits per lookup. Shared by M and G. */
    static const uint32_t table[16]={
        0x00000000U,0x1db71064U,0x3b6e20c8U,0x26d930acU,
        0x76dc4190U,0x6b6b51f4U,0x4db26158U,0x5005713cU,
        0xedb88320U,0xf00f9344U,0xd6d6a3e8U,0xcb61b38cU,
        0x9b64c2b0U,0x86d3d2d4U,0xa00ae278U,0xbdbdf21cU
    };
    while (length--) {
        c ^= *data++;
        c=(c>>4)^table[c&15U];
        c=(c>>4)^table[c&15U];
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
    MrFrameProfile(frame,type,session,step,MR_WIRE_PROFILE);
}
int MrValid(const uint8_t *frame, uint8_t type, uint64_t session, uint64_t step)
{
    return MrValidProfile(frame,type,session,step,MR_WIRE_PROFILE);
}
