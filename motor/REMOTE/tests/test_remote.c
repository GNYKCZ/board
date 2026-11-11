/* Last modified: 2026-11-08 13:15:11 UTC+8. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "stm32f10x.h"
MockPeripheral mock_regs[16], channels[3], mock_bkp;
#include "../motor_remote.c"
#if THREE_BOARD_IP570_DRIVE
static unsigned stream_enabled, stream_angle_due, stream_supply_due, stream_clock;
#endif

static void reset(void)
{
    memset(mock_regs,0,sizeof(mock_regs)); memset(channels,0,sizeof(channels));
    memset((void *)&g_mr,0,sizeof(g_mr));
    spi_active=spi_done=dma_finished=adc_done=ready_event=boundary_done=0;
    hello_active=hello_due=have_cs=0; boot_id=1; prepared_session=0; step=0; last_cs=0;
    last_encoder=MR_POSITION_ZERO; position_counts=0;
#if THREE_BOARD_IP570_VENDOR_MATCH == 6
    motion_ff_mv=0;
#endif
#if MR_LOW_SPEED_COMP
    memset(&low_speed,0,sizeof(low_speed));
#endif
#if THREE_BOARD_IP570_DRIVE
    stream_enabled=stream_angle_due=stream_supply_due=stream_clock=0;
    memset(&timing,0,sizeof(timing));
    adc_fault_detail=0;
    adc1_run_config(); ADC1->CR2|=1U<<20;
    TIM3->CR1=0x81; TIM3->CCR1=MR_ANGLE_PHASE_US*MR_PWM_TICKS_PER_US;
    TIM3->CCMR1=7U<<4; TIM3->CR2=4U<<4;
    ADC2->CR2=1U|(7U<<17)|(1U<<20);
    key_ready=key_edge=key_request=key_high_tracking=0; key_released=1;
    pre_adc=preview_due=0; pre_count=key_after_count=0; pre_tick=preview_tick=0;
    memset(pre_state,0,sizeof(pre_state)); pre_position=pre_angle=0; heartbeat_ticks=0;
#if MR_STATIONARY_TAKEOVER
    still_count=still_index=capture_retries=0; pre_still=capture_check=capture_retry=0;
#else
    pre_velocity=pre_angular_velocity=0; pre_upright_count=0;
#endif
    for (unsigned n=0;n<MR_ADC_RING;++n) { angle_ring[n]=MR_ANGLE_ZERO+1U; }
    for (unsigned n=0;n<8U;++n) { supply_ring[n]=1354U; }
    angle_count=MR_ADC_WINDOW; supply_count=8; supply_index=0; supply_sum=8U*1354U;
    supply_started=angle_age_us=angle_spread=supply_raw_mv=0;
    supply_triggered=1; angle_dma_left=MR_ADC_RING;
    DMA1_Channel1->CNDTR=32; DMA1_Channel1->CCR=1U; TIM2->DIER=12U;
#endif
    g_mr.session=42; g_mr.state=MR_IDLE;
#if MR_LONG_RUN
    g_mr.min_interval_us=UINT32_MAX;
#endif
    GPIOA->IDR=1U<<5;
    TIM4->CNT=MR_POSITION_ZERO;
}
static void advance(unsigned us)
{
#if THREE_BOARD_IP570_DRIVE
    if (stream_enabled) {
        while (us--) {
            unsigned flags=0U;
            ++stream_clock; TIM2->CNT=(uint16_t)(TIM2->CNT+1U);
            TIM3->CNT=(stream_clock%MR_ANGLE_INTERVAL_US)*MR_PWM_TICKS_PER_US;
            /* Model the TIM3 OC1REF rising edge through TRGO and ADC1. */
            if ((TIM3->CR1&1U) && TIM3->CNT==TIM3->CCR1 &&
                (TIM3->CCMR1&(7U<<4))==(7U<<4) &&
                (TIM3->CR2&(7U<<4))==(4U<<4) &&
                (ADC1->CR2&((1U<<20)|(7U<<17)|1U))==((1U<<20)|(4U<<17)|1U)) {
                stream_angle_due=stream_clock+21U;
            }
            if (stream_angle_due==stream_clock) {
                unsigned left=DMA1_Channel1->CNDTR;
                ADC1->SR|=2U;
                if ((ADC1->CR2&(1U<<8)) && (DMA1_Channel1->CCR&1U)) {
                    angle_ring[MR_ADC_RING-left]=MR_ANGLE_ZERO+1U;
                    DMA1_Channel1->CNDTR=left==1U?MR_ADC_RING:left-1U;
                }
            }
            if (stream_supply_due==stream_clock) { ADC2->DR=1354U; ADC2->SR=2U; }
            if ((TIM2->DIER&2U) && TIM2->CNT==TIM2->CCR1) { flags|=2U; }
            if ((TIM2->DIER&4U) && TIM2->CNT==TIM2->CCR2) {
                flags|=4U;
            }
            if ((TIM2->DIER&8U) && TIM2->CNT==TIM2->CCR3) {
                flags|=8U;
            }
            TIM2->SR=flags;
            if (flags) { TIM2_IRQHandler(); TIM2->SR=0; }
            if ((ADC2->CR2&((1U<<22)|(1U<<20)|(7U<<17)|1U))==
                ((1U<<22)|(1U<<20)|(7U<<17)|1U)) {
                ADC2->CR2 &= ~(1U<<22); stream_supply_due=stream_clock+21U;
            }
            if (stream_clock%100U==0 && TIM3->DIER) {
                TIM3->SR=1U; TIM3_IRQHandler();
            }
        }
        return;
    }
#endif
    TIM2->CNT=(uint16_t)(TIM2->CNT+us);
}
static void trigger_sample(void)
{
#if THREE_BOARD_IP570_DRIVE
    if (!stream_enabled) {
        TIM2->CCR2=(uint16_t)(now_us()+80U);
        supply_started=now_us();
    }
#endif
    TIM1->SR=1; TIM1_UP_IRQHandler();
}
static void complete(void)
{
    advance(230); DMA1_Channel3->CNDTR=0;
    DMA1->ISR=0x20; DMA1_Channel2_IRQHandler(); MrPoll();
}
#if THREE_BOARD_IP570_DRIVE
static void pre_sample_values(unsigned adc,unsigned encoder)
{
    unsigned i; uint32_t before=pre_count;
    if (spi_active) {
        MrFrame(rx,MR_ARMED,42,0); MrPut64(rx+32,1); MrPut32(rx+60,MrCrc(rx,60)); complete();
    }
    TIM4->CNT=encoder;
    advance(20000); trigger_sample();
    for (i=0;i<MR_ADC_WINDOW;++i) { adc_samples[i]=adc; }
    advance(211); DMA1->ISR=2; DMA1_Channel1_IRQHandler(); MrPoll();
    assert(pre_count==before+1 && !TIM3->CCR4 && !(TIM3->CCER&(1U<<12)));
    if (spi_active) {
        MrFrame(rx,MR_ARMED,42,0); MrPut64(rx+32,1); MrPut32(rx+60,MrCrc(rx,60)); complete();
    }
}
static void pre_sample(void) { pre_sample_values(MR_ANGLE_ZERO,MR_POSITION_ZERO); }
#endif
static FILE *long_outputs;
static void sample_and_read_at(uint16_t encoder)
{
    unsigned i;
#if THREE_BOARD_IP570_SHADOW
    TIM4->CNT=encoder;
#else
    (void)encoder;
#endif
    trigger_sample();
#if THREE_BOARD_IP570_DRIVE
    ADC2->DR=1354; ADC2->SR=2;
#endif
    for (i=0;i<MR_ADC_WINDOW;i++) adc_samples[i]=3100;
#if THREE_BOARD_IP570_SHADOW
    for (i=0;i<MR_ADC_WINDOW;i++) adc_samples[i]=MR_ANGLE_ZERO+1U;
#endif
    advance(211); DMA1->ISR=2; DMA1_Channel1_IRQHandler();
    MrPoll();
    if (g_mr.state!=MR_SEND_Y) {
        fprintf(stderr,"sample step=%u state=%u fault=%u clock=%u\n",step,g_mr.state,g_mr.fault,now_us());
    }
    assert(g_mr.state==MR_SEND_Y);
    MrPoll(); assert(spi_active);
#if THREE_BOARD_IP570_SHADOW
    assert((int32_t)MrGet32(tx+32)==scale_measurement(MR_POSITION_ZERO-(int32_t)encoder,MR_POSITION_Q16_NUMERATOR));
    assert((int32_t)MrGet32(tx+36)==-101);
#endif
    complete(); assert(g_mr.state==MR_WAIT_RESULT);
#if THREE_BOARD_IP570_DRIVE
    advance(5800); /* Model READY from G approximately 6 ms after sampling. */
#else
    advance(100);
#endif
    EXTI->PR=1U<<14; EXTI15_10_IRQHandler();
    MrPoll(); assert(g_mr.state==MR_READ_RESULT);
    MrFrame(rx,MR_RESULT,42,step);
#if THREE_BOARD_IP570_SHADOW
    MrPut64(rx+32,(uint64_t)-(INT64_C(1)<<32));
#elif MR_INPUT_PUBLIC
#if THREE_BOARD_IP570
    int64_t output=0;
#else
    int64_t output=mr_public_expected[step%MR_RECORD_STEPS];
#endif
    if (long_outputs) { assert(fread(&output,sizeof(output),1,long_outputs)==1); }
    MrPut64(rx+32,(uint64_t)output);
#else
    MrPut64(rx+32,0);
#endif
    MrPut32(rx+60,MrCrc(rx,60));
}
static void sample_and_read(void) { sample_and_read_at(MR_POSITION_ZERO+2U); }
static void reach_boundary(void)
{
#if THREE_BOARD_IP570_DRIVE
    uint32_t old_ccer=TIM3->CCER, old_duty=TIM3->CCR4;
    if (stream_enabled) {
        advance(MR_APPLY_US+100U-elapsed(CURRENT_RECORD.sample_tick));
        assert(boundary_done && g_mr.state==MR_WAIT_BOUNDARY);
        MrPoll();
        return;
    }
    assert(g_mr.state==MR_WAIT_APPLY && !TIM3->DIER);
    TIM2->CNT=(uint16_t)(CURRENT_RECORD.sample_tick+MR_APPLY_US-1U);
    TIM3->SR=1U;
    /* Carrier events before the scheduled timer must leave the old PWM alone. */
    assert(TIM3->CCER==old_ccer && TIM3->CCR4==old_duty);
    advance(1U); TIM2->SR=2U; TIM2_IRQHandler();
    assert(!(TIM3->CCER&(1U<<12)) && TIM3->DIER==1U);
#endif
    assert(g_mr.state==MR_WAIT_BOUNDARY);
    advance(30); TIM3->SR=1; TIM3_IRQHandler(); MrPoll();
}
#if MR_LOW_SPEED_COMP
static void test_low_speed_pwm(int direction)
{
    const int64_t request=direction*(INT64_C(5)<<29); /* +/-0.625 V */
    unsigned row, boosted=0;
    int32_t peak=0;
    reset();
    for (row=0;row<180U;++row) {
        int32_t pwm, base;
        TIM2->CNT=(uint16_t)(65000U+row*20000U);
        sample_and_read_at((uint16_t)(MR_POSITION_ZERO-direction*185));
        MrPut64(rx+32,(uint64_t)request); MrPut32(rx+60,MrCrc(rx,60));
        complete(); reach_boundary();
        base=MrDrivePwm(request,CURRENT_RECORD.supply_mv);
        pwm=CURRENT_RECORD.applied_pwm;
        if (pwm!=base) { ++boosted; }
        if (direction*pwm>peak) { peak=direction*pwm; }
        assert(direction*pwm>=direction*base && (row>=53U || pwm==base));
        advance(100); MrPoll(); assert(spi_active);
        assert(MrValid(tx,MR_APPLIED,42,row) && (int64_t)MrGet64(tx+32)==request);
        assert((int32_t)MrGet32(tx+44)==pwm);
        complete(); assert(g_mr.state==MR_IDLE && g_mr.count==row+1U);
    }
    assert(boosted==16U && peak==MrDrivePwm(INT64_C(26214)*MR_TRIM_Q32_SCALE,12000U));
}
#endif
int main(int argc, char **argv)
{
    unsigned i,j;
    uint8_t f[64];
    assert(MrCrc((const uint8_t *)"123456789",9)==0xcbf43926U);
#if MR_LOW_SPEED_COMP
    test_low_speed_pwm(1);
    test_low_speed_pwm(-1);
#endif
    MrFrame(f,MR_RESULT,42,5); MrPut32(f+60,MrCrc(f,60));
    assert(MrValid(f,MR_RESULT,42,5));
    assert(!MrValid(f,MR_RESULT,41,5)); assert(!MrValid(f,MR_RESULT,42,4));
    for (i=0;i<64;i++) {
        for (j=0;j<8;j++) {
            f[i]^=(uint8_t)(1U<<j);
            assert(!MrValid(f,MR_RESULT,42,5));
            f[i]^=(uint8_t)(1U<<j);
        }
    }
    reset();
    g_mr.state=MR_WAIT_START; g_mr.session=0;
    hello_due=1; MrPoll(); assert(spi_active && hello_active);
    MrFrame(rx,MR_START,42,0); MrPut64(rx+32,1); MrPut32(rx+60,MrCrc(rx,60));
    complete(); assert(g_mr.state==MR_WAIT_START); /* stale START cannot bypass PREPARED */
    advance(101); hello_due=1; MrPoll();
    MrFrame(rx,MR_PREPARED,42,0); MrPut64(rx+32,1); MrPut32(rx+60,MrCrc(rx,60));
    complete(); assert(g_mr.state==MR_WAIT_START && prepared_session==42);
#if THREE_BOARD_IP570_DRIVE
    advance(101); hello_due=1; MrPoll();
    MrFrame(rx,MR_START,42,0); MrPut64(rx+32,1); MrPut32(rx+60,MrCrc(rx,60));
    complete(); assert(g_mr.state==MR_WAIT_START && !g_mr.session); /* No key authorization. */
    GPIOA->IDR=0; EXTI->PR=1U<<5; EXTI9_5_IRQHandler();
    advance(6000); MrPoll(); assert(!key_request && g_mr.state==MR_WAIT_START);
    GPIOA->IDR=1U<<5;
    advance(101); hello_due=1; MrPoll();
    MrFrame(rx,MR_ARMED,42,0); MrPut64(rx+32,1); MrPut32(rx+60,MrCrc(rx,60));
    complete(); assert(key_ready);
#if MR_STATIONARY_TAKEOVER
    for (i=0;i<STILL_SAMPLES;++i) { pre_sample_values(MR_ANGLE_ZERO+1U,MR_POSITION_ZERO+2U); }
#else
    pre_sample(); pre_sample(); pre_sample();
#endif
    GPIOA->IDR=0; EXTI->PR=1U<<5; EXTI9_5_IRQHandler();
    advance(4999); MrPoll(); assert(!key_request);
    advance(1); MrPoll(); assert(key_request && !key_released);
#if MR_STATIONARY_TAKEOVER
    pre_sample_values(MR_ANGLE_ZERO+1U,MR_POSITION_ZERO+2U);
#else
    pre_sample();
#endif
    advance(1001); MrPoll(); assert(spi_active);
    MrFrame(rx,MR_START,42,0); MrPut64(rx+32,1); MrPut32(rx+60,MrCrc(rx,60));
    MrPut32(rx+40,pre_count); MrPut32(rx+60,MrCrc(rx,60));
    complete(); assert(g_mr.state==MR_IDLE && g_mr.session==42);
    EXTI->PR=1U<<5; EXTI9_5_IRQHandler(); assert(g_mr.state==MR_IDLE); /* Same-press bounce. */
    GPIOA->IDR=1U<<5; MrPoll(); advance(20000); MrPoll(); assert(key_released);
#else
    advance(101); hello_due=1; MrPoll();
    MrFrame(rx,MR_START,42,0); MrPut64(rx+32,1); MrPut32(rx+60,MrCrc(rx,60));
    complete(); assert(g_mr.state==MR_IDLE && g_mr.session==42);
#endif
    if (argc==3) {
        assert(MR_LONG_RUN);
        long_outputs=fopen(argv[1],"rb"); assert(long_outputs);
    }
    for (i=0;i<MR_MAX_STEPS;i++) {
        TIM2->CNT=(uint16_t)(65000U+i*20000U); /* exercise timer rollover */
        sample_and_read(); complete();
#if THREE_BOARD_IP570_SHADOW
        assert(CURRENT_RECORD.requested_u_q32==(-(INT64_C(1)<<32)));
#endif
        reach_boundary(); assert(g_mr.state==MR_SEND_ACK);
        advance(100); MrPoll(); assert(spi_active); complete();
        assert(g_mr.count==i+1);
        assert(g_mr.state==(i+1==MR_MAX_STEPS?MR_DONE:MR_IDLE));
#if THREE_BOARD_IP570_DRIVE
        if (i+1<MR_MAX_STEPS) {
            assert(TIM3->CCR4==600U && (TIM3->CCER&(1U<<12)));
            assert(GPIOB->BSRR==(1U<<12) && GPIOB->BRR==(1U<<13));
        } else { assert(TIM3->CCR4==0 && !(TIM3->CCER&(1U<<12))); }
#else
        assert(TIM3->CCR4==0 && !(TIM3->CCER&(1U<<12)));
#endif
    }
#if MR_LONG_RUN
    assert(g_mr.ticks==4096 && g_mr.overwritten_rows==4072 && g_mr.active_step==4095);
    assert(g_mr.min_interval_us==20000 && g_mr.max_interval_us==20000);
    assert(g_mr.max_ack_us>g_mr.max_boundary_us && g_mr.max_ack_us<MR_ACK_DEADLINE_US);
    for (i=4096-24;i<4096;++i) {
        assert(g_mr.records[i%MR_RECORD_STEPS].step==i);
        assert(!g_mr.records[i%MR_RECORD_STEPS].fault);
    }
#endif
#if THREE_BOARD_IP570_DRIVE
    {
        /* Export an old spread spike and a separate whole-window jump with the tail. */
        char output[6000];
        unsigned used=0;
        adc_peaks[0][0]=adc_tail[(MR_MAX_STEPS-1U)%MR_RECORD_STEPS];
        adc_peaks[0][0].row=3U;
        adc_peaks[1][0]=adc_peaks[0][0];
        adc_peaks[1][0].row=5U;
        USART1->DR='A'; USART1->SR=(1U<<5)|(1U<<7);
        dump_poll();
        output[used++]=(char)USART1->DR;
        USART1->SR=1U<<7;
        while (adc_dump && used<sizeof(output)-1U) {
            dump_poll();
            output[used++]=(char)USART1->DR;
        }
        output[used]='\0';
        assert(!adc_dump && strstr(output,"ADC15,rows=4096,")==output);
        assert(strstr(output,",period_us=100,phase_us=40\n"));
        assert(strstr(output,"\nT,4073,") && strstr(output,"\nT,4096,"));
        assert(strstr(output,"\nP,3,") && strstr(output,"\nJ,5,") && strstr(output,"\nADC END\n"));
    }
#endif
    if (long_outputs) {
        FILE *dump=fopen(argv[2],"w");
        const volatile uint8_t *bytes=(const volatile uint8_t *)&g_mr;
        assert(dump && fgetc(long_outputs)==EOF);
        for (i=0;i<sizeof(g_mr);++i) { fprintf(dump,"%02x",(unsigned)bytes[i]); }
        fputc('\n',dump);
        fclose(dump); fclose(long_outputs); long_outputs=NULL;
    }
#if MR_LONG_RUN
    reset(); sample_and_read(); complete();
    reach_boundary();
    TIM2->CNT=(uint16_t)(CURRENT_RECORD.sample_tick+MR_ACK_DEADLINE_US-200U);
    MrPoll(); assert(spi_active); complete();
    assert(g_mr.state==MR_FAULT &&
           g_mr.fault==(THREE_BOARD_IP570_DRIVE?MR_APPLY_TIMEOUT:MR_DEADLINE) && g_mr.count==0);
#endif
#if THREE_BOARD_IP570_DRIVE
    /* Reproduce power-on BSS, then use the same origin setup as MrInit. */
    reset(); last_encoder=0; position_counts=0;
    encoder_origin_init(); g_mr.state=MR_WAIT_START; prepared_session=42;
    pre_sample(); pre_sample();
    assert(pre_position==0 && position_counts==0 && pre_state[0]==0);
    pre_sample_values(MR_ANGLE_ZERO,MR_POSITION_ZERO+20U);
    assert(position_counts==20 && pre_position==-143);
#if THREE_BOARD_IP570_BDF2
    assert(pre_state[0]==6266 && pre_state[1]==0);
    pre_sample();
    assert(pre_state[0]==0 && pre_state[1]==6266);
#endif
    reset(); g_mr.state=MR_WAIT_START; prepared_session=42;
    for (i=0;i<4200U;++i) { pre_sample_values(MR_ANGLE_ZERO-10U,MR_POSITION_ZERO-20U); }
    assert(g_mr.count==0 && g_mr.ticks==0 && pre_count==4200U);
#if THREE_BOARD_IP570_BDF2
    assert(pre_state[0]==-26812 && pre_state[1]==-26812);
#elif MR_STATIONARY_TAKEOVER
    {
        static const int32_t j[2][2]=IP570_OBSERVER_J_Q16;
        assert(pre_still);
        for (i=0;i<2U;++i) {
            int64_t jy=(int64_t)j[i][0]*pre_position+(int64_t)j[i][1]*pre_angle;
            assert(pre_state[i]==-(jy+(jy<0?-32768:32768))/65536);
        }
    }
#else
    assert(pre_upright_count==100U);
    assert(pre_velocity==0 && pre_angular_velocity==0);
    /* [143,0,1005,0] predicts [143,-30,1011,640] before subtracting Jy. */
#if THREE_BOARD_IP570_VENDOR_MATCH
    assert(pre_state[0]==583 && pre_state[1]==-24415);
#else
    assert(pre_state[0]==-2796 && pre_state[1]==-37477);
#endif
#endif
    assert(pre_state[2]==0 && pre_state[3]==0);
#if MR_STATIONARY_TAKEOVER
    reset(); g_mr.state=MR_WAIT_START; prepared_session=42;
    key_ready=key_request=1;
    for (i=0;i<STILL_SAMPLES;++i) { pre_sample_values(MR_ANGLE_ZERO+171U,MR_POSITION_ZERO); }
    assert(!key_preview_requested());
    for (i=0;i<STILL_SAMPLES;++i) { pre_sample_values(MR_ANGLE_ZERO+170U,MR_POSITION_ZERO); }
    assert(key_preview_requested());
    reset(); g_mr.state=MR_WAIT_START; prepared_session=42;
    key_ready=key_request=1;
    for (i=0;i<STILL_SAMPLES;++i) {
        pre_sample_values(MR_ANGLE_ZERO,MR_POSITION_ZERO+2U*i);
        assert(!key_preview_requested());
    }
    for (i=0;i<STILL_SAMPLES;++i) {
        pre_sample_values(MR_ANGLE_ZERO,MR_POSITION_ZERO);
        assert(key_preview_requested()==(i==STILL_SAMPLES-1U));
    }
    advance(101); hello_due=1; preview_due=0;
    MrPoll(); assert(spi_active && tx[3]==MR_HELLO);
    MrFrame(rx,MR_START,42,0); MrPut64(rx+32,1); MrPut32(rx+40,pre_count);
    MrPut32(rx+60,MrCrc(rx,60)); complete();
    assert(g_mr.state==MR_IDLE && capture_check);
    TIM4->CNT=MR_POSITION_ZERO+2U;
    trigger_sample();
    for (i=0;i<MR_ADC_WINDOW;++i) { adc_samples[i]=MR_ANGLE_ZERO; }
    MrPoll();
    assert(g_mr.state==MR_WAIT_START && capture_retry && capture_retries==1U &&
           !spi_active && !g_mr.session && !(TIM2->DIER&2U) && !TIM3->CCR4);
    advance(101); MrPoll();
    assert(spi_active && tx[3]==MR_HELLO && MrGet64(tx+48)==0U);
    MrFrame(rx,MR_PREPARED,43,0); MrPut64(rx+32,1);
    MrPut32(rx+60,MrCrc(rx,60)); complete();
    assert(prepared_session==43U && key_request && !key_ready && !key_preview_requested());
    g_mr.state=MR_ADC; capture_check=1;
    assert(first_sample_still(pre_position,pre_angle) && !capture_retry && !capture_check);
#endif
    reset(); g_mr.state=MR_WAIT_START; prepared_session=42;
    key_request=1; key_after_count=1; pre_count=3; hello_due=1;
    MrPoll(); assert(spi_active);
    MrFrame(rx,MR_START,42,0); MrPut64(rx+32,1); MrPut32(rx+40,2); MrPut32(rx+60,MrCrc(rx,60));
    complete(); assert(g_mr.fault==MR_SEQUENCE_ERROR && !TIM3->CCR4 && !(TIM3->CCER&(1U<<12)));
    assert(timing.start_seen && timing.start_seq==2 && timing.current_seq==3 && timing.reject==16U);
    {
        char output[640];
        unsigned used=0;
        USART1->DR='T'; USART1->SR=(1U<<5)|(1U<<7);
        dump_poll(); output[used++]=(char)USART1->DR;
        USART1->SR=1U<<7;
        while (adc_dump && used<sizeof(output)-1U) {
            dump_poll(); output[used++]=(char)USART1->DR;
        }
        output[used]=0;
        assert(!adc_dump && strstr(output,"MT START ")==output);
        assert(strstr(output,"start_seq=2") && strstr(output,"current_seq=3") && strstr(output,"reject=16"));
        assert(strstr(output,"MT ROUND row=0 ") && strstr(output,"fault=6"));
        USART1->SR=0;
    }
    reset(); g_mr.state=MR_WAIT_START; prepared_session=42;
    key_request=1; key_after_count=1; pre_count=3; hello_due=1;
    preview_tick=(uint16_t)(now_us()-MR_PERIOD_US);
    MrPoll(); assert(spi_active);
    MrFrame(rx,MR_START,42,0); MrPut64(rx+32,1); MrPut32(rx+40,3); MrPut32(rx+60,MrCrc(rx,60));
    complete(); assert(g_mr.fault==MR_SEQUENCE_ERROR && !TIM3->CCR4);
    assert(timing.reject==8U && timing.sample_age>=MR_PERIOD_US);
    reset(); g_mr.state=MR_FAULT; g_mr.fault=MR_ADC_ERROR;
    prepared_session=42; key_request=1; pre_count=3; key_after_count=1; hello_due=1;
    MrPoll(); assert(spi_active);
    MrFrame(rx,MR_START,42,0); MrPut64(rx+32,1); MrPut32(rx+40,3); MrPut32(rx+60,MrCrc(rx,60));
    complete(); assert(g_mr.state==MR_FAULT && g_mr.fault==MR_ADC_ERROR && !TIM3->CCER);
    reset(); step=MR_DRIVE_WARMUP_STEPS;
    TIM3->CCR4=600U; TIM3->CCER=1U<<12; GPIOB->BSRR=1U<<12;
    sample_and_read();
    MrPut64(rx+32,INT64_C(2)<<32); MrPut32(rx+60,MrCrc(rx,60));
    complete();
    assert(TIM3->CCR4==600U && TIM3->CCER==(1U<<12) && GPIOB->BSRR==(1U<<12));
    reach_boundary();
    assert(TIM3->CCR4==1200U && (TIM3->CCER&(1U<<12)));
    assert(GPIOB->BSRR==(1U<<13) && GPIOB->BRR==(1U<<12));
    TIM2->SR=2; TIM2_IRQHandler();
    assert(g_mr.fault==MR_APPLY_TIMEOUT && TIM3->CCR4==0 && !(TIM3->CCER&(1U<<12)));
    /* Pending timer updates after a trip must never revive sampling or PWM. */
    trigger_sample();
    TIM3->SR=1; TIM3_IRQHandler();
    assert(g_mr.state==MR_FAULT && g_mr.fault==MR_APPLY_TIMEOUT);
    assert(TIM3->CCR4==0 && !(TIM3->CCER&(1U<<12)) && primask==0);
    reset(); sample_and_read();
    TIM2->CNT=(uint16_t)(CURRENT_RECORD.sample_tick+MR_COMMAND_DEADLINE_US-230U);
    spi_started=now_us();
    complete(); /* Valid frame completed exactly at the command cutoff. */
    assert(g_mr.fault==MR_COMMAND_TIMEOUT && g_mr.state==MR_FAULT && !TIM3->CCER);
    reset(); sample_and_read(); complete();
    TIM2->CNT=TIM2->CCR1; TIM2->SR=2U; TIM2_IRQHandler();
    advance(151U); TIM3->SR=1U; TIM3_IRQHandler();
    assert(g_mr.fault==MR_APPLY_TIMEOUT && g_mr.state==MR_FAULT && !TIM3->CCER);
    for (i=0U;i<3U;++i) {
        int64_t request=i==1U?-(INT64_C(16)<<32):(INT64_C(16)<<32);
        reset(); sample_and_read();
        CURRENT_RECORD.supply_mv=i==0U?12000U:i==1U?7000U:14000U;
        MrPut64(rx+32,(uint64_t)request); MrPut32(rx+60,MrCrc(rx,60));
        complete(); reach_boundary();
        assert(g_mr.state==MR_SEND_ACK && !g_mr.fault);
        assert(CURRENT_RECORD.requested_u_q32==request);
        assert(CURRENT_RECORD.applied_pwm==(i==0U?6900:i==1U?-6900:
            (THREE_BOARD_IP570_VENDOR_MATCH>=3?6171:5914)));
    }
    {
        /* ADC offsets immediately below and above the capture and run limits. */
        static const struct {
            uint32_t step;
            int offset;
            enum MrFault fault;
        } cases[]={
#if MR_STATIONARY_TAKEOVER
            {0U, 170, MR_OK}, {0U,-170, MR_OK},
            {0U, 171, MR_CAPTURE_ERROR}, {0U,-171, MR_CAPTURE_ERROR},
#else
            {0U, 136, MR_OK}, {0U,-136, MR_OK},
            {0U, 137, MR_CAPTURE_ERROR}, {0U,-137, MR_CAPTURE_ERROR},
#endif
            {1U, 227, MR_OK}, {1U,-227, MR_OK},
            {1U, 228, MR_CAPTURE_ERROR}, {1U,-228, MR_CAPTURE_ERROR}
        };
        unsigned k;
        for (k=0U;k<sizeof(cases)/sizeof(cases[0]);++k) {
            uint16_t sample=(uint16_t)((int)MR_ANGLE_ZERO+cases[k].offset);
            reset(); step=cases[k].step;
            trigger_sample();
            for (i=0;i<MR_ADC_WINDOW;++i) { adc_samples[i]=sample; }
            ADC2->DR=1354; ADC2->SR=2;
            advance(211); DMA1->ISR=2; DMA1_Channel1_IRQHandler(); MrPoll();
            assert(g_mr.fault==cases[k].fault);
            if (cases[k].fault) {
                assert(g_mr.state==MR_FAULT && !(TIM3->CCER&(1U<<12)));
            } else {
                assert(g_mr.state==MR_SEND_Y);
            }
        }
    }
    for (i=0;i<2U;++i) {
        reset(); step=8U;
        sample_and_read_at(MR_POSITION_ZERO+(i==0U?1000:-1000));
        assert(CURRENT_RECORD.y_position==(i==0U?-7127:7127));
        complete(); reach_boundary();
        assert(g_mr.state==MR_SEND_ACK && !g_mr.fault);
#if THREE_BOARD_IP570_VENDOR_MATCH == 6
        assert(CURRENT_RECORD.requested_u_q32 == -(INT64_C(1)<<32));
        assert(motion_ff_mv == (i==0U ? -134 : 134));
        assert(TIM3->CCR4 == (i==0U ? 680U : 519U) && (TIM3->CCER&(1U<<12)));
#else
        assert(TIM3->CCR4==600U && (TIM3->CCER&(1U<<12)));
#endif
        advance(100); MrPoll(); assert(spi_active); complete();
        assert(g_mr.state==MR_IDLE && step==9U && g_mr.count==9U);
    }
    for (i=0;i<2U;++i) {
        reset(); step=MR_DRIVE_WARMUP_STEPS;
        TIM3->CCR4=600; TIM3->CCER=1U<<12;
        trigger_sample();
        for (j=0;j<MR_ADC_WINDOW;++j) { adc_samples[j]=MR_ANGLE_ZERO+(i==0U?400U:0U); }
        ADC2->DR=i==1U?500U:1354U; ADC2->SR=2;
        advance(211); DMA1->ISR=2; DMA1_Channel1_IRQHandler(); MrPoll();
        if (i==1U) {
            TIM2->CCR3=now_us(); TIM2->SR=8U; TIM2_IRQHandler();
        }
        assert(g_mr.state==MR_FAULT && TIM3->CCR4==0 && !(TIM3->CCER&(1U<<12)));
        assert(g_mr.fault==(i==0U?MR_CAPTURE_ERROR:MR_RANGE_ERROR));
    }
    /* Fractional ADC codes reach Q16, even with two extreme samples. */
    {
        uint32_t mean;
        for (i=0;i<MR_ADC_WINDOW;++i) { adc_samples[i]=MR_ANGLE_ZERO+(i<5U); }
        assert(angle_measure(adc_samples,&mean)==-31 && mean==MR_ANGLE_ZERO);
        adc_samples[0]=4095U;
        adc_samples[MR_ADC_WINDOW-1U]=0U;
        assert(angle_measure(adc_samples,&mean)==-31 && mean==MR_ANGLE_ZERO);
    }
    /* 环回窗口、预热、新鲜度和供电突变都经过实际采样入口。 */
    reset();
    for (i=0;i<MR_ADC_RING;++i) { angle_ring[i]=1000U; }
    for (i=0;i<MR_ADC_WINDOW;++i) { angle_ring[(22U+i)%MR_ADC_RING]=(uint16_t)(3000U+i); }
    DMA1_Channel1->CNDTR=27U;
    TIM2->CNT=1000U; TIM2->CCR2=1000U; supply_started=1000U;
    angle_dma_left=28U; /* One new DMA sample arrived after the previous monitor. */
    assert(adc_snapshot() && angle_age_us==720U && angle_spread==14U);
    assert(adc_samples[0]==3000U && adc_samples[14]==3014U);
    angle_count=MR_ADC_WINDOW-1U; assert(!adc_snapshot());
    angle_count=MR_ADC_WINDOW; supply_count=7U; assert(!adc_snapshot());
    supply_count=8U; advance(1201U); assert(!adc_snapshot());
    reset(); angle_count=0; supply_count=0; supply_triggered=0;
    supply_sum=0; memset(supply_ring,0,sizeof(supply_ring));
    for (i=0U;i<MR_ADC_WINDOW+2U;++i) {
        TIM2->CNT=(uint16_t)(65000U+i*MR_ANGLE_INTERVAL_US); TIM2->CCR2=now_us(); TIM2->SR=4U;
        DMA1_Channel1->CNDTR=31U-i;
        TIM2_IRQHandler();
        assert(!g_mr.fault && (uint16_t)TIM2->CCR2==(uint16_t)(now_us()+MR_ANGLE_INTERVAL_US));
    }
    assert(angle_count==MR_ADC_WINDOW);
    for (i=0U;i<9U;++i) {
        TIM2->CNT=(uint16_t)(65075U+i*1000U); TIM2->CCR3=now_us();
        TIM2->SR=8U; ADC2->SR=2U; ADC2->DR=1354U;
        TIM2_IRQHandler(); assert(!g_mr.fault);
    }
    assert(supply_count==8U && supply_sum==1354U*8U);
    TIM2->CNT=(uint16_t)(now_us()+1000U); TIM2->CCR3=now_us();
    TIM2->SR=8U; ADC2->SR=2U; ADC2->DR=1340U;
    TIM2_IRQHandler(); assert(supply_sum==1354U*7U+1340U);
    TIM2->CNT=(uint16_t)(now_us()+1000U); TIM2->CCR3=now_us();
    TIM2->SR=8U; ADC2->SR=2U; ADC2->DR=500U;
    TIM2_IRQHandler();
    assert(g_mr.fault==MR_RANGE_ERROR && !TIM2->DIER && !TIM3->CCER);
    reset(); key_ready=1; pre_count=2; TIM2->CCR2=now_us(); TIM2->SR=4U;
    DMA1_Channel1->CNDTR=angle_dma_left; TIM2_IRQHandler();
    assert(g_mr.fault==MR_ADC_ERROR && !TIM3->CCER && (adc_fault_detail&255U)==6U);
    assert(begin_spi(MR_HELLO,MR_FAULT,MR_FAULT));
    assert((MrGet32(tx+56)>>8)==adc_fault_detail && !(MrGet32(tx+56)&2U));
    reset(); TIM2->CCR3=now_us(); TIM2->SR=8U; ADC2->SR=0U;
    TIM2_IRQHandler(); assert(g_mr.fault==MR_ADC_ERROR && (adc_fault_detail&255U)==8U);
    /* Cold boot: empty windows, real start requests, first two previews,
     * then the existing G ARMED exchange makes M key-ready. */
    reset(); stream_enabled=1; g_mr.state=MR_WAIT_START;
    angle_count=supply_count=0; supply_triggered=0;
    angle_dma_left=MR_ADC_RING; supply_sum=0;
    memset((void *)angle_ring,0,sizeof(angle_ring)); memset(supply_ring,0,sizeof(supply_ring));
    TIM2->CCR2=MR_ANGLE_MONITOR_US; TIM2->CCR3=75U;
    for (i=0U;i<2U;++i) {
        advance(20000U); trigger_sample(); MrPoll();
        assert(!g_mr.fault && pre_count==i+1U && !spi_active);
    }
    assert(angle_count==MR_ADC_WINDOW && supply_count==8U && supply_sum==1354U*8U);
    prepared_session=42; MrPoll();
    assert(spi_active && tx[3]==MR_PREVIEW && MrGet64(tx+16)==2U);
    MrFrame(rx,MR_ARMED,42,0); MrPut64(rx+32,1); MrPut32(rx+60,MrCrc(rx,60));
    complete(); assert(key_ready && !g_mr.fault && !TIM3->CCER);
    /* Neither a missing DMA transfer nor a wrong trigger selection can be
     * hidden by the simulation generating samples on every compare event. */
    for (i=0U;i<2U;++i) {
        reset(); stream_enabled=1; g_mr.state=MR_WAIT_START; supply_triggered=0;
        TIM2->CCR2=MR_ANGLE_MONITOR_US; TIM2->CCR3=75U;
        if (i==0U) { ADC1->CR2=(ADC1->CR2&~(7U<<17))|(3U<<17); }
        else { DMA1_Channel1->CCR=0; }
        advance(301U);
        assert(g_mr.fault==MR_ADC_ERROR && (adc_fault_detail&255U)==6U && !TIM3->CCER);
    }
    /* 连续硬件事件与收包、10 ms 切换、回执和 20 ms 下一拍交错执行。 */
    reset(); stream_enabled=1;
    TIM2->CCR2=MR_ANGLE_MONITOR_US; TIM2->CCR3=75U;
    for (i=0U;i<200U;++i) {
        if (i) { advance(20000U-elapsed(g_mr.records[(i-1U)%24U].sample_tick)); }
        sample_and_read(); complete(); reach_boundary();
        advance(100U); MrPoll(); complete();
        assert(g_mr.count==i+1U && g_mr.state==MR_IDLE && !g_mr.fault);
    }
    stream_enabled=0;
#endif
    reset(); sample_and_read(); rx[32]^=1; complete();
    assert(g_mr.state==MR_FAULT && g_mr.fault==MR_FRAME_ERROR);
    reset(); sample_and_read(); MrPut64(rx+16,1); MrPut32(rx+60,MrCrc(rx,60)); complete();
    assert(g_mr.fault==MR_FRAME_ERROR);
    reset(); sample_and_read(); MrPut64(rx+32,(uint64_t)MR_U_LIMIT_Q32+1U); MrPut32(rx+60,MrCrc(rx,60)); complete();
    assert(g_mr.fault==MR_RANGE_ERROR);
    reset(); sample_and_read(); TIM2->SR=2; TIM2_IRQHandler(); MrPoll();
    assert(g_mr.fault==(THREE_BOARD_IP570_DRIVE?MR_COMMAND_TIMEOUT:MR_DEADLINE) &&
           g_mr.state==MR_FAULT && !spi_active);
    reset(); sample_and_read(); DMA1->ISR=0x80; DMA1_Channel2_IRQHandler();
    assert(g_mr.fault==MR_SPI_ERROR);
    reset(); sample_and_read(); advance(601); MrPoll();
    assert(g_mr.fault==MR_SPI_ERROR);
    reset(); EXTI->PR=1U<<5; EXTI9_5_IRQHandler(); MrPoll();
    assert(g_mr.fault==MR_LOCAL_STOP);
    reset(); trigger_sample(); trigger_sample();
    assert(g_mr.fault==MR_OVERRUN);
    assert(scale_measurement(-1,MR_POSITION_Q16_NUMERATOR)==-7);
    assert(scale_measurement(1,MR_ANGLE_Q16_NUMERATOR)==101);
    printf("PASS: CRC 512 bit flips, binding, %u rounds, wrap, deadline, DMA, range, stop, overrun; %s\n", MR_MAX_STEPS,
           THREE_BOARD_IP570_DRIVE?"PWM drive, capture and terminal shutdown checked":"PWM stays disabled");
    return 0;
}
