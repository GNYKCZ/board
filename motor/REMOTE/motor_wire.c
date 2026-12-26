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
#if LIVE52_SHARED_RETRY
    /* Byte stores also support unaligned wire buffers. */
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8);
    p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24);
#else
    unsigned i;
    for (i=0; i<4; ++i) { p[i]=(uint8_t)(v>>(8*i)); }
#endif
}
void MrPut64(uint8_t *p, uint64_t v)
{
#if LIVE52_SHARED_RETRY
    MrPut32(p,(uint32_t)v);
    MrPut32(p+4,(uint32_t)(v>>32));
#else
    unsigned i;
    for (i=0; i<8; ++i) { p[i]=(uint8_t)(v>>(8*i)); }
#endif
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
#if LIVE52_MG1125
void MrPut16(uint8_t *p, uint16_t v)
{
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8);
}
uint16_t MrGet16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1]<<8));
}
static uint32_t crc_update(uint32_t c,const uint8_t *data,uint32_t length)
{
#else
uint32_t MrCrc(const uint8_t *data, uint32_t length)
{
    uint32_t c=0xffffffffU;
#endif
#if LIVE52_COMPACT
    /* Same reflected CRC-32 polynomial, one read per byte. */
    static const uint32_t table[256]={
        0x00000000U,0x77073096U,0xee0e612cU,0x990951baU,0x076dc419U,0x706af48fU,0xe963a535U,0x9e6495a3U,
        0x0edb8832U,0x79dcb8a4U,0xe0d5e91eU,0x97d2d988U,0x09b64c2bU,0x7eb17cbdU,0xe7b82d07U,0x90bf1d91U,
        0x1db71064U,0x6ab020f2U,0xf3b97148U,0x84be41deU,0x1adad47dU,0x6ddde4ebU,0xf4d4b551U,0x83d385c7U,
        0x136c9856U,0x646ba8c0U,0xfd62f97aU,0x8a65c9ecU,0x14015c4fU,0x63066cd9U,0xfa0f3d63U,0x8d080df5U,
        0x3b6e20c8U,0x4c69105eU,0xd56041e4U,0xa2677172U,0x3c03e4d1U,0x4b04d447U,0xd20d85fdU,0xa50ab56bU,
        0x35b5a8faU,0x42b2986cU,0xdbbbc9d6U,0xacbcf940U,0x32d86ce3U,0x45df5c75U,0xdcd60dcfU,0xabd13d59U,
        0x26d930acU,0x51de003aU,0xc8d75180U,0xbfd06116U,0x21b4f4b5U,0x56b3c423U,0xcfba9599U,0xb8bda50fU,
        0x2802b89eU,0x5f058808U,0xc60cd9b2U,0xb10be924U,0x2f6f7c87U,0x58684c11U,0xc1611dabU,0xb6662d3dU,
        0x76dc4190U,0x01db7106U,0x98d220bcU,0xefd5102aU,0x71b18589U,0x06b6b51fU,0x9fbfe4a5U,0xe8b8d433U,
        0x7807c9a2U,0x0f00f934U,0x9609a88eU,0xe10e9818U,0x7f6a0dbbU,0x086d3d2dU,0x91646c97U,0xe6635c01U,
        0x6b6b51f4U,0x1c6c6162U,0x856530d8U,0xf262004eU,0x6c0695edU,0x1b01a57bU,0x8208f4c1U,0xf50fc457U,
        0x65b0d9c6U,0x12b7e950U,0x8bbeb8eaU,0xfcb9887cU,0x62dd1ddfU,0x15da2d49U,0x8cd37cf3U,0xfbd44c65U,
        0x4db26158U,0x3ab551ceU,0xa3bc0074U,0xd4bb30e2U,0x4adfa541U,0x3dd895d7U,0xa4d1c46dU,0xd3d6f4fbU,
        0x4369e96aU,0x346ed9fcU,0xad678846U,0xda60b8d0U,0x44042d73U,0x33031de5U,0xaa0a4c5fU,0xdd0d7cc9U,
        0x5005713cU,0x270241aaU,0xbe0b1010U,0xc90c2086U,0x5768b525U,0x206f85b3U,0xb966d409U,0xce61e49fU,
        0x5edef90eU,0x29d9c998U,0xb0d09822U,0xc7d7a8b4U,0x59b33d17U,0x2eb40d81U,0xb7bd5c3bU,0xc0ba6cadU,
        0xedb88320U,0x9abfb3b6U,0x03b6e20cU,0x74b1d29aU,0xead54739U,0x9dd277afU,0x04db2615U,0x73dc1683U,
        0xe3630b12U,0x94643b84U,0x0d6d6a3eU,0x7a6a5aa8U,0xe40ecf0bU,0x9309ff9dU,0x0a00ae27U,0x7d079eb1U,
        0xf00f9344U,0x8708a3d2U,0x1e01f268U,0x6906c2feU,0xf762575dU,0x806567cbU,0x196c3671U,0x6e6b06e7U,
        0xfed41b76U,0x89d32be0U,0x10da7a5aU,0x67dd4accU,0xf9b9df6fU,0x8ebeeff9U,0x17b7be43U,0x60b08ed5U,
        0xd6d6a3e8U,0xa1d1937eU,0x38d8c2c4U,0x4fdff252U,0xd1bb67f1U,0xa6bc5767U,0x3fb506ddU,0x48b2364bU,
        0xd80d2bdaU,0xaf0a1b4cU,0x36034af6U,0x41047a60U,0xdf60efc3U,0xa867df55U,0x316e8eefU,0x4669be79U,
        0xcb61b38cU,0xbc66831aU,0x256fd2a0U,0x5268e236U,0xcc0c7795U,0xbb0b4703U,0x220216b9U,0x5505262fU,
        0xc5ba3bbeU,0xb2bd0b28U,0x2bb45a92U,0x5cb36a04U,0xc2d7ffa7U,0xb5d0cf31U,0x2cd99e8bU,0x5bdeae1dU,
        0x9b64c2b0U,0xec63f226U,0x756aa39cU,0x026d930aU,0x9c0906a9U,0xeb0e363fU,0x72076785U,0x05005713U,
        0x95bf4a82U,0xe2b87a14U,0x7bb12baeU,0x0cb61b38U,0x92d28e9bU,0xe5d5be0dU,0x7cdcefb7U,0x0bdbdf21U,
        0x86d3d2d4U,0xf1d4e242U,0x68ddb3f8U,0x1fda836eU,0x81be16cdU,0xf6b9265bU,0x6fb077e1U,0x18b74777U,
        0x88085ae6U,0xff0f6a70U,0x66063bcaU,0x11010b5cU,0x8f659effU,0xf862ae69U,0x616bffd3U,0x166ccf45U,
        0xa00ae278U,0xd70dd2eeU,0x4e048354U,0x3903b3c2U,0xa7672661U,0xd06016f7U,0x4969474dU,0x3e6e77dbU,
        0xaed16a4aU,0xd9d65adcU,0x40df0b66U,0x37d83bf0U,0xa9bcae53U,0xdebb9ec5U,0x47b2cf7fU,0x30b5ffe9U,
        0xbdbdf21cU,0xcabac28aU,0x53b39330U,0x24b4a3a6U,0xbad03605U,0xcdd70693U,0x54de5729U,0x23d967bfU,
        0xb3667a2eU,0xc4614ab8U,0x5d681b02U,0x2a6f2b94U,0xb40bbe37U,0xc30c8ea1U,0x5a05df1bU,0x2d02ef8dU,
    };
#if LIVE52_SHARED_RETRY
    /* Process four bytes at a time, then the short tail. */
    while (length>=4U) {
        c=(c>>8)^table[(c^data[0])&255U];
        c=(c>>8)^table[(c^data[1])&255U];
        c=(c>>8)^table[(c^data[2])&255U];
        c=(c>>8)^table[(c^data[3])&255U];
        data+=4; length-=4U;
    }
#endif
    while (length--) { c=(c>>8)^table[(c^*data++)&255U]; }
#else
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
#endif
#if LIVE52_MG1125
    return c;
}
uint32_t MrCrc(const uint8_t *data,uint32_t length)
{
    return crc_update(0xffffffffU,data,length)^0xffffffffU;
}
uint32_t MrBoundCrc(const uint8_t *data,uint32_t length,uint64_t session)
{
    /* Only the foreground wire codec calls this. Cache the CRC state of
     * LE64(session) || mode, refreshed on session change. */
    static uint64_t cached;
    static uint32_t seed;
    if (session!=cached || !session) {
        uint8_t prefix[9];
        MrPut64(prefix,session);
        prefix[8]=MR_MODE_BYTE;
        seed=crc_update(0xffffffffU,prefix,sizeof(prefix));
        cached=session;
    }
    return crc_update(seed,data,length)^0xffffffffU;
#else
    return c^0xffffffffU;
#endif
}
#if LIVE52_COMPACT
/* The master clocks a full result slot even for a payload-free READ. */
unsigned MrFrameBytes(uint8_t type)
{
    switch (type) {
#if LIVE52_MG1125
    case MR_MEAS: return 17U;
    case MR_READ: case MR_RESULT: case MR_CONFIRM: case MR_RESEND_MEAS:
    case MR_RESEND_READ: case MR_REPLAY: return 15U;
    case MR_APPLIED: return 27U;
#else
    case MR_MEAS: return 28U;
#if LIVE52_GUARD
#if LIVE52_SHARED_RETRY
    case MR_RESEND_READ: case MR_REPLAY:
#endif
    case MR_CONFIRM:
#endif
    case MR_READ: case MR_RESULT: case MR_RESEND_MEAS: return 24U;
    case MR_APPLIED: return 40U;
#endif
    default: return MR_FRAME_BYTES;
    }
}
#if LIVE52_MG1125
void MrSealFor(uint8_t *frame,uint64_t session)
{
    unsigned n=MrFrameBytes(MrFrameType(frame))-4U;
    MrPut32(frame+n,n==MR_FRAME_BYTES-4U?MrCrc(frame,n):MrBoundCrc(frame,n,session));
}
#else
void MrSeal(uint8_t *frame)
{
    unsigned n=MrFrameBytes(frame[3])-4U;
    MrPut32(frame+n,MrCrc(frame,n));
}
#endif
#endif
void MrFrameProfile(uint8_t *frame, uint8_t type, uint64_t session, uint64_t step, uint32_t profile)
{
    memset(frame,0,MR_FRAME_BYTES);
#if LIVE52_COMPACT
    if (MrFrameBytes(type)!=MR_FRAME_BYTES) {
        if (step>=MR_MAX_STEPS || profile!=MR_WIRE_PROFILE) { return; }
        frame[0]=(uint8_t)step; frame[1]=(uint8_t)(step>>8);
#if LIVE52_MG1125
        frame[2]=type;
#else
        frame[2]=MR_MODE_BYTE; frame[3]=type;
        MrPut64(frame+4,session);
#endif
        return;
    }
#endif
    frame[0]='M'; frame[1]='G'; frame[2]=2; frame[3]=type;
    MrPut32(frame+4,MR_FRAME_BYTES);
    MrPut64(frame+8,session);
    MrPut64(frame+16,step);
    MrPut32(frame+24,profile);
    MrPut32(frame+28,frame_profile_version(profile));
}
int MrValidProfile(const uint8_t *frame, uint8_t type, uint64_t session, uint64_t step, uint32_t profile)
{
#if LIVE52_COMPACT
    unsigned n=MrFrameBytes(type)-4U;
    if (n!=MR_FRAME_BYTES-4U) {
#if LIVE52_MG1125
        return session && profile==MR_WIRE_PROFILE && step<MR_MAX_STEPS &&
            frame[2]==type && MrGet16(frame)==step &&
            MrGet32(frame+n)==MrBoundCrc(frame,n,session);
#else
        return profile==MR_WIRE_PROFILE && step<MR_MAX_STEPS &&
            frame[2]==MR_MODE_BYTE && frame[3]==type &&
            ((unsigned)frame[0]|(unsigned)frame[1]<<8)==step &&
            MrGet64(frame+4)==session && MrGet32(frame+n)==MrCrc(frame,n);
#endif
    }
#endif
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
