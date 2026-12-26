/* Last modified: 2026-11-08 21:08:33 UTC+8. */
#include "stm32f10x.h"
#include "motor_remote.h"
#include "motor_ready.h"
#include "../../Common/live52_links.h"
#include <string.h>
#if THREE_BOARD_IP570_DRIVE
#include <stdio.h>
#endif
#if THREE_BOARD_IP570
#include "public_vectors_ip570.h"
#else
#include "public_vectors.h"
#endif

typedef char MrRecordLayoutCheck[(sizeof(MrRecord)==48)?1:-1];
typedef char MrDiagnosticsLayoutCheck[(sizeof(MrDiagnostics)==(MR_LONG_RUN?1216U:1184U))?1:-1];
volatile MrDiagnostics g_mr;
static uint8_t tx[MR_FRAME_BYTES], rx[MR_FRAME_BYTES];
#if THREE_BOARD_IP570_DRIVE
#define MR_ADC_RING 32U
#define MR_ADC_WINDOW 15U
#define MR_ADC_PEAKS 8U
#define MR_ADC_EVENT_SPREAD 16U
#define MR_ADC_EVENT_JUMP_Q16 1144U /* About 1 degree. */
#define MR_ANGLE_INTERVAL_US 100U
/* At low duty, center the 20 us ADC aperture in the quiet part of the cycle. */
#define MR_ANGLE_PHASE_US 40U
#define MR_ANGLE_MONITOR_US 80U
#define MR_PWM_TICKS_PER_US 72U
#define MR_ANGLE_ACQUIRE_US 20U
#define MR_SUPPLY_INTERVAL_US IP570_SUPPLY_INTERVAL_US
#if MR_ADC_WINDOW >= MR_ADC_RING || IP570_SUPPLY_COUNT != 8U
#error ADC window sizes must match the fixed ring layout
#endif
static volatile uint16_t angle_ring[MR_ADC_RING];
static uint16_t supply_ring[8], supply_index;
static volatile uint16_t supply_count, angle_count, angle_dma_left, supply_started;
static volatile uint32_t supply_sum;
static uint8_t supply_triggered;
static volatile uint16_t angle_age_us, angle_spread, supply_raw_mv;
static volatile uint32_t adc_fault_detail;
#if IP570_EXPERIMENT_D
static volatile uint16_t d_adc_monitor_age_us;
#endif
typedef struct {
    uint16_t samples[MR_ADC_WINDOW];
    uint16_t spread, age_us, tick, supply_mv;
    int16_t previous_pwm;
    int32_t angle_q16, delta_q16;
    uint32_t row;
} MrAdcWindow;
static MrAdcWindow adc_tail[MR_RECORD_STEPS], adc_peaks[2][MR_ADC_PEAKS];
static unsigned adc_rows, adc_events[2];
static uint8_t adc_dump;
static char adc_line[320];
/* Outside g_mr to preserve the binary dump format. */
static uint32_t max_checked_us, checked_row;
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
typedef struct {
    uint16_t sample_tick, encoder, supply_mv, angle_age_us, angle_spread;
    uint16_t samples[MR_ADC_WINDOW];
    uint8_t  adc_ok;
} WlStashSlot;
static WlStashSlot wl_stash[2];
static volatile uint8_t wl_stash_head, wl_stash_tail, wl_stash_len;
static volatile uint8_t wl_missed_step, wl_boundary_armed, wl_consec_miss, wl_max_consec_miss;
static volatile uint8_t wl_step_stashed;
static volatile uint32_t wl_total_misses, wl_max_late_us, wl_stashed_cnt;
#endif
static unsigned adc_line_pos, adc_line_len;
static struct {
    uint64_t session;
    uint32_t first_preview, last_preview, start_seq, current_seq, key_seq, read_row;
    uint16_t first_preview_tick, last_preview_tick, start_tick, sample_tick, sample_age;
    uint16_t read_tick, fault_tick, rx_left, tx_left;
    uint8_t start_seen, reject, read_valid, fault_phase;
} timing;
#else
#define MR_ADC_WINDOW 10U
#endif
static volatile uint16_t adc_samples[MR_ADC_WINDOW];
static volatile uint8_t adc_done, spi_done, boundary_done;
static MrReadyGate result_ready;
#if LIVE52_RETRY
static unsigned resent_row, resend_count;
#endif
static volatile uint8_t spi_active, hello_due;
#if LIVE52_GUARD
static uint8_t hello_active;
static volatile uint8_t dma_finished;
enum { READ_INITIAL, WAIT_CONFIRM, FETCH_CONFIRM, SEND_REPLAY };
#if LIVE52_SHARED_RETRY
static uint8_t replay_reason, have_candidate;
#endif
static volatile uint8_t read_stage;
static int64_t candidate;
volatile struct {
    uint32_t fault, state, row, stage, status, flags, rx_left, tx_left;
    uint8_t rx[64], tx[64];
} g_mr_failure;
#else
static uint8_t hello_active, dma_finished;
#endif
static uint16_t spi_started, last_cs, last_encoder, dump_index;
static int32_t position_counts;
static uint32_t step;
#define CURRENT_RECORD (g_mr.records[step % MR_RECORD_STEPS])
static uint8_t dump_active;
static uint8_t have_cs;
static uint64_t boot_id, prepared_session;
#if IP570_LOCAL_EXPERIMENT
static volatile uint32_t heartbeat_ticks;
#else
static uint32_t heartbeat_ticks;
#endif
static uint16_t now_us(void);
static uint16_t elapsed(uint16_t start);
#if THREE_BOARD_IP570_DRIVE
static volatile uint8_t key_ready, key_edge, key_request;
static volatile uint8_t pre_adc;
static uint8_t preview_due;
static uint16_t pre_tick, pre_encoder, preview_tick;
static uint32_t pre_count;
static uint32_t key_after_count;
static volatile int32_t pending_pwm;
#if THREE_BOARD_IP570_VENDOR_MATCH == 6
static int32_t motion_ff_mv;
static MrMotionFfState motion_ff;
#endif
#if MR_LOW_SPEED_COMP
static MrLowSpeedState low_speed;
#endif
static int32_t pre_state[4], pre_position, pre_angle;
#if MR_STATIONARY_TAKEOVER
/* Keep the legacy names for the existing mode. Three latest snapshots
 * estimate velocity over 40 ms; up to seven bound the recent excursion. */
enum { STILL_SAMPLES=7, TAKEOVER_MIN_SAMPLES=3 };
static int32_t still_samples[STILL_SAMPLES][2];
static int32_t takeover_velocity, takeover_angular_velocity;
static int32_t takeover_position, takeover_angle;
static unsigned still_index, still_count, capture_retries;
static uint8_t pre_still, capture_check, capture_retry;
#else
static int32_t pre_velocity, pre_angular_velocity;
static unsigned pre_upright_count;
#endif
#if IP570_LOCAL_EXPERIMENT
static volatile uint8_t key_released;
#else
static uint8_t key_released;
#endif
static uint8_t key_high_tracking;
static uint16_t key_edge_at, key_high_at;
#if IP570_LOCAL_EXPERIMENT
static uint32_t open_b_reset_flags;
static volatile uint8_t open_b_listening, open_b_running;
static volatile uint8_t open_b_key_pending;
static volatile uint16_t open_b_key_tick;
#endif
static int key_preview_requested(void)
{
#if MR_STATIONARY_TAKEOVER
    if (!key_ready || !pre_still) { return 0; }
#endif
    return key_request && pre_count>key_after_count;
}
static void key_poll(void)
{
    if (GPIOA->IDR&(1U<<5)) {
        key_edge=0;
        if (!key_high_tracking) { key_high_at=now_us(); key_high_tracking=1; }
        if (elapsed(key_high_at)>=20000U) { key_released=1; }
    } else {
        key_high_tracking=0;
        if (key_edge && elapsed(key_edge_at)>=5000U) {
            key_edge=0;
            if (key_ready && pre_count>=2U && key_released && g_mr.state==MR_WAIT_START
                ) {
                key_request=1; key_after_count=pre_count; key_released=0; hello_due=1;
            }
        }
    }
}
static void watchdog_refresh(void)
{
#if defined(__CC_ARM) || defined(__arm__) || defined(__thumb__)
    *(volatile uint32_t *)0x40003000UL=0xaaaaU;
#endif
}
static void watchdog_init(void)
{
#if defined(__CC_ARM) || defined(__arm__) || defined(__thumb__)
    volatile uint32_t *wd=(volatile uint32_t *)0x40003000UL;
    wd[0]=0x5555U; wd[1]=3U; wd[2]=125U; /* LSI nominal 40 kHz, about 100 ms. */
    wd[0]=0xaaaaU; wd[0]=0xccccU;
#endif
}
#endif
static int waiting(void)
{
    return g_mr.state==MR_WAIT_START || g_mr.state==MR_DONE ||
        (g_mr.state==MR_FAULT && g_mr.fault!=MR_LOCAL_STOP);
}

static uint16_t now_us(void) { return (uint16_t)TIM2->CNT; }
static uint16_t elapsed(uint16_t start) { return (uint16_t)(now_us()-start); }
static void encoder_origin_init(void)
{
    TIM4->CNT=MR_POSITION_ZERO;
    last_encoder=(uint16_t)TIM4->CNT;
    position_counts=0;
}
static void motor_zero(void)
{
    TIM3->CCR4=0;
    TIM3->CCER &= ~(1U<<12); /* Disable the physical PWM output immediately. */
    GPIOB->CRL=(GPIOB->CRL&~0xf0U)|0x20U;
    GPIOB->BRR=1U<<1; /* Drive the PWM input low even while CC4 is disabled. */
    GPIOB->BRR=(1U<<12)|(1U<<13);
}
static void stop(enum MrFault fault)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    motor_zero();
#if LIVE52_GUARD
    if (!g_mr_failure.fault) {
        g_mr_failure.status=SPI1->SR;
        g_mr_failure.flags=DMA1->ISR;
        g_mr_failure.rx_left=DMA1_Channel2->CNDTR;
        g_mr_failure.tx_left=DMA1_Channel3->CNDTR;
    }
#endif
#if THREE_BOARD_IP570_VENDOR_MATCH == 6
    MrMotionFfReset(&motion_ff); motion_ff_mv=0;
#endif
#if THREE_BOARD_IP570_DRIVE
    if (g_mr.state!=MR_FAULT) {
        timing.fault_tick=now_us();
        timing.fault_phase=(uint8_t)g_mr.state;
        timing.rx_left=(uint16_t)DMA1_Channel2->CNDTR;
        timing.tx_left=(uint16_t)DMA1_Channel3->CNDTR;
    }
#endif
    TIM1->DIER=(fault==MR_LOCAL_STOP)?0U:1U;
    TIM2->DIER=0;
    TIM3->DIER=0;
    EXTI->IMR &= ~(1U<<14);
    ADC1->CR2 &= ~(3U|(1U<<20));
    DMA1_Channel1->CCR=0;
    DMA1_Channel2->CCR=0;
    DMA1_Channel3->CCR=0;
    SPI1->CR2=0;
    SPI1->CR1 &= ~(1U<<6);
    GPIOA->BSRR=1U<<15;
    spi_active=0; prepared_session=0;
#if LIVE52_GUARD
    if (!g_mr_failure.fault) {
        g_mr_failure.state=g_mr.state;
        g_mr_failure.row=step+1U;
        g_mr_failure.stage=read_stage;
        memcpy((void *)g_mr_failure.rx,rx,sizeof(rx));
        memcpy((void *)g_mr_failure.tx,tx,sizeof(tx));
        g_mr_failure.fault=fault;
    }
#endif
    if (g_mr.state!=MR_FAULT) {
        g_mr.fault=fault;
        if (step<MR_MAX_STEPS && (!MR_LONG_RUN || g_mr.state==MR_WAIT_APPLY ||
            (g_mr.state>=MR_ADC && g_mr.state<=MR_SEND_ACK))) {
            CURRENT_RECORD.fault=fault;
        }
    }
    g_mr.state=MR_FAULT;
    __set_PRIMASK(key);
}
static int bounded_clear(volatile uint32_t *reg, uint32_t mask)
{
    uint32_t count=1000000U;
    while ((*reg&mask)!=0 && --count) { }
    return count!=0;
}
/* HELLO flags retain key-ready in bit 1; upper bytes diagnose a latched ADC fault.
 * Reasons: 1/2 ADC1 reset/calibration, 3/4 ADC2 reset/calibration,
 * 5 angle late, 6 angle DMA stalled, 7 supply late, 8 supply EOC missing,
 * 9 DMA error, 10 snapshot invalid, 11 preview overrun, 12 processing late. */
static void adc_fail(unsigned reason)
{
#if THREE_BOARD_IP570_DRIVE
    if (g_mr.state!=MR_FAULT) {
        adc_fault_detail=reason|((DMA1_Channel1->CNDTR&255U)<<8)|((ADC2->SR&255U)<<16);
    }
#else
    (void)reason;
#endif
    stop(MR_ADC_ERROR);
}
static void adc1_run_config(void)
{
#if THREE_BOARD_IP570_DRIVE
    /* TIM3 TRGO triggers regular ADC1 conversions. Arm after the DMA and
     * both timers are ready. */
    ADC1->CR2=1U|(1U<<8)|(4U<<17);
#else
    ADC1->CR2=1U|(1U<<8)|(7U<<17)|(1U<<20);
#endif
}
static int clock_init(void)
{
    uint32_t count=1000000U;
    RCC->CR |= 1U<<16;
    while (!(RCC->CR&(1U<<17)) && --count) { }
    if (!count) { return 0; }
    FLASH->ACR=0x12;
    /* HSE 8 MHz, PLL x9, APB1 /2, ADC /6 = 12 MHz. */
    RCC->CFGR=(7U<<18)|(1U<<16)|(4U<<8)|(2U<<14);
    RCC->CR |= 1U<<24;
    count=1000000U;
    while (!(RCC->CR&(1U<<25)) && --count) { }
    if (!count) { return 0; }
    RCC->CFGR |= 2U;
    count=1000000U;
    while ((RCC->CFGR&12U)!=8U && --count) { }
    return count!=0;
}
static void irq_init(IRQn_Type irq, unsigned priority)
{
    NVIC_ClearPendingIRQ(irq);
    NVIC_SetPriority(irq,priority);
    NVIC_EnableIRQ(irq);
}
static int adc_init(void)
{
    unsigned settling;
    ADC1->CR2=1;
    for (settling=0; settling<7200; ++settling) { __NOP(); }
    ADC1->SMPR2=7U<<9; /* Long settling time on the angle potentiometer. */
    ADC1->SQR1=0;
    ADC1->SQR3=3;
    ADC1->CR2 |= 1U<<3;
    if (!bounded_clear(&ADC1->CR2,1U<<3)) { adc_fail(1U); return 0; }
    ADC1->CR2 |= 1U<<2;
    if (!bounded_clear(&ADC1->CR2,1U<<2)) { adc_fail(2U); return 0; }
    adc1_run_config();
#if THREE_BOARD_IP570_DRIVE
    GPIOA->CRL &= ~(0xfU<<24); /* Vendor battery input PA6. */
    ADC2->CR2=1;
    for (settling=0;settling<7200;++settling) { __NOP(); }
    ADC2->SMPR2=7U<<18; ADC2->SQR1=0; ADC2->SQR3=6;
    ADC2->CR2 |= 1U<<3;
    if (!bounded_clear(&ADC2->CR2,1U<<3)) { adc_fail(3U); return 0; }
    ADC2->CR2 |= 1U<<2;
    if (!bounded_clear(&ADC2->CR2,1U<<2)) { adc_fail(4U); return 0; }
    ADC2->CR2=1U|(7U<<17)|(1U<<20);
#endif
    DMA1_Channel1->CPAR=(uint32_t)&ADC1->DR;
#if THREE_BOARD_IP570_DRIVE
    DMA1_Channel1->CMAR=(uint32_t)angle_ring;
    DMA1_Channel1->CNDTR=MR_ADC_RING;
    DMA1_Channel1->CCR=(1U<<12)|(1U<<10)|(1U<<8)|(1U<<7)|(1U<<5)|(1U<<3)|1U;
    angle_dma_left=MR_ADC_RING;
#else
    DMA1_Channel1->CMAR=(uint32_t)adc_samples;
#endif
    return 1;
}
static int begin_spi(uint8_t type, enum MrState expected, enum MrState next)
{
    uint32_t key;
#if LIVE52_COMPACT
    unsigned transfer_bytes;
#endif
    if (spi_active || (have_cs && elapsed(last_cs)<100U)) { return 0; }
#if THREE_BOARD_IP570_DRIVE
#if LIVE52_GUARD
    /* A grant fetch supplies clocks only. Skip header generation and CRC. */
    if (type==MR_CONFIRM) { memset(tx,0,MR_FRAME_BYTES); }
    else
#endif
    MrFrame(tx,type,type==MR_HELLO?0:type==MR_PREVIEW?prepared_session:g_mr.session,
            type==MR_HELLO?0:type==MR_PREVIEW?pre_count:step);
#else
    MrFrame(tx,type,type==MR_HELLO?0:g_mr.session,type==MR_HELLO?0:step);
#endif
    if (type==MR_HELLO) {
        MrPut64(tx+32,boot_id);
        MrPut32(tx+40,g_mr.state);
        MrPut32(tx+44,g_mr.fault);
        MrPut64(tx+48,prepared_session);
#if THREE_BOARD_IP570_DRIVE
        MrPut32(tx+56,(adc_fault_detail<<8)|
                (g_mr.state==MR_WAIT_START && key_ready && pre_count>=2U
                 ?2U:0U));
#endif
    }
#if THREE_BOARD_IP570_DRIVE
    if (type==MR_PREVIEW) {
        unsigned i;
        for (i=0;i<4U;++i) { MrPut32(tx+32U+4U*i,(uint32_t)pre_state[i]); }
        MrPut32(tx+48,(uint32_t)pre_position); MrPut32(tx+52,key_preview_requested()?1U:0U);
        MrPut32(tx+56,(uint32_t)pre_angle);
    }
#endif
#if LIVE52_SHARED_RETRY
    if (type==MR_REPLAY) { MrPut64(tx+MR_DATA_OFFSET,replay_reason); }
#endif
    if (type==MR_MEAS) {
        MrPut32(tx+MR_DATA_OFFSET,(uint32_t)CURRENT_RECORD.y_position);
        MrPut32(tx+MR_DATA_OFFSET+4,(uint32_t)CURRENT_RECORD.y_angle);
#if LIVE52_MG1125
        MrPut16(tx+MR_DATA_OFFSET+8,CURRENT_RECORD.sample_tick);
#else
        MrPut32(tx+MR_DATA_OFFSET+8,CURRENT_RECORD.sample_tick);
#endif
#if THREE_BOARD_IP570_DRIVE && !LIVE52_COMPACT
        MrPut32(tx+MR_DATA_OFFSET+12,angle_age_us);
        MrPut32(tx+MR_DATA_OFFSET+16,angle_spread);
#endif
    }
    if (type==MR_VIRTUAL_APPLIED || type==MR_APPLIED) {
        MrPut64(tx+MR_DATA_OFFSET,(uint64_t)CURRENT_RECORD.requested_u_q32);
#if LIVE52_MG1125
        MrPut16(tx+MR_DATA_OFFSET+8,CURRENT_RECORD.boundary_tick);
        MrPut32(tx+MR_DATA_OFFSET+10,(uint32_t)CURRENT_RECORD.applied_pwm);
        MrPut32(tx+MR_DATA_OFFSET+14,CURRENT_RECORD.supply_mv);
        MrPut16(tx+MR_DATA_OFFSET+18,CURRENT_RECORD.result_done);
#else
        MrPut32(tx+MR_DATA_OFFSET+8,CURRENT_RECORD.boundary_tick);
        MrPut32(tx+MR_DATA_OFFSET+12,(uint32_t)CURRENT_RECORD.applied_pwm);
        MrPut32(tx+MR_DATA_OFFSET+16,CURRENT_RECORD.supply_mv);
#if THREE_BOARD_IP570_DRIVE
        MrPut32(tx+MR_DATA_OFFSET+20,CURRENT_RECORD.result_done);
#if !LIVE52_COMPACT
        MrPut32(tx+56,supply_raw_mv);
#endif
#endif
#endif
    }
#if LIVE52_GUARD
    if (type!=MR_CONFIRM) { MrSealFor(tx,g_mr.session); }
#else
    MrSealFor(tx,g_mr.session);
#endif
#if LIVE52_COMPACT
    transfer_bytes=MrFrameBytes(type);
#endif
    key=__get_PRIMASK();
    __disable_irq();
    if (g_mr.state!=(uint32_t)expected) { __set_PRIMASK(key); return 0; }
#if LIVE52_SHARED_RETRY
    /* Check again after frame construction with interrupts masked. No
     * frame may restart the original sample timer or move its compare. */
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
    if ((type==MR_REPLAY && elapsed(CURRENT_RECORD.sample_tick)>=MR_REPLAY_BEFORE_US) ||
        (type==MR_MEAS && resent_row==step+1U && elapsed(CURRENT_RECORD.sample_tick)>=8000U)) {
#else
    if ((type==MR_REPLAY && elapsed(CURRENT_RECORD.sample_tick)>=MR_REPLAY_BEFORE_US) ||
        (type==MR_MEAS && resent_row==step+1U && elapsed(CURRENT_RECORD.sample_tick)>=2000U)) {
#endif
        stop(MR_COMMAND_TIMEOUT);
        __set_PRIMASK(key);
        return 0;
    }
    if (type==MR_REPLAY) {
        resent_row=step+1U;
        ++resend_count;
        replay_reason=0;
    }
#endif
    g_mr.state=next;
#if LIVE52_GUARD
    if (type==MR_CONFIRM) { read_stage=FETCH_CONFIRM; }
#endif
    DMA1_Channel2->CCR=0;
    DMA1_Channel3->CCR=0;
    DMA1->IFCR=0xff0U;
    (void)SPI1->DR; (void)SPI1->SR;
    DMA1_Channel2->CMAR=(uint32_t)rx;
    DMA1_Channel3->CMAR=(uint32_t)tx;
#if LIVE52_COMPACT
    DMA1_Channel2->CNDTR=transfer_bytes;
    DMA1_Channel3->CNDTR=transfer_bytes;
#else
    DMA1_Channel2->CNDTR=MR_FRAME_BYTES;
    DMA1_Channel3->CNDTR=MR_FRAME_BYTES;
#endif
    spi_done=0; dma_finished=0; spi_active=1;
    spi_started=now_us();
    SPI1->CR1 |= 1U<<6;
    GPIOA->BRR=1U<<15;
    DMA1_Channel2->CCR=(2U<<12)|(1U<<7)|(1U<<3)|(1U<<1)|1U;
    DMA1_Channel3->CCR=(2U<<12)|(1U<<7)|(1U<<4)|(1U<<3)|1U;
    SPI1->CR2=3U;
    __set_PRIMASK(key);
    return 1;
}
static void finish_spi(void)
{
    if (!spi_active) { return; }
    if (elapsed(spi_started)>=600U) { stop(MR_SPI_ERROR); return; }
#if LIVE52_GUARD
    if (!dma_finished) { return; }
    if (DMA1_Channel2->CNDTR || DMA1_Channel3->CNDTR ||
        (DMA1->ISR&(DMA_ISR_TEIF2|DMA_ISR_TEIF3)) ||
        (SPI1->SR&(SPI_SR_OVR|SPI_SR_MODF|SPI_SR_CRCERR|SPI_SR_RXNE))) {
        stop(MR_SPI_ERROR); return;
    }
    /* Wait for TXE and !BSY under the original 600 us transfer bound. */
    if ((SPI1->SR&(SPI_SR_BSY|SPI_SR_TXE))!=SPI_SR_TXE) { return; }
#else
    if (!dma_finished || (SPI1->SR&(1U<<7))) { return; }
    if (DMA1_Channel3->CNDTR!=0 || (SPI1->SR&((1U<<6)|(1U<<5)))) {
        stop(MR_SPI_ERROR); return;
    }
#endif
    SPI1->CR2=0;
    DMA1_Channel2->CCR=0;
    DMA1_Channel3->CCR=0;
    GPIOA->BSRR=1U<<15;
    last_cs=now_us(); have_cs=1;
#if THREE_BOARD_IP570_DRIVE
    if (MrFrameType(tx)==MR_PREVIEW && MrGet32(tx+52)==1U) {
        if (timing.session!=prepared_session) { timing.first_preview=0U; }
        timing.session=prepared_session;
        timing.last_preview=(uint32_t)MrGet64(tx+16);
        timing.last_preview_tick=last_cs;
        if (!timing.first_preview) {
            timing.first_preview=timing.last_preview;
            timing.first_preview_tick=last_cs;
        }
#if LIVE52_GUARD
    } else if (MrFrameType(tx)==MR_READ || (g_mr.state==MR_READ_RESULT && read_stage==FETCH_CONFIRM)) {
#else
    } else if (MrFrameType(tx)==MR_READ) {
#endif
        timing.read_row=step+1U;
        timing.read_tick=last_cs;
        timing.read_valid=0;
    }
#endif
    spi_active=0; spi_done=1;
}
int MrInit(void)
{
    unsigned i;
#if IP570_LOCAL_EXPERIMENT
    open_b_reset_flags=RCC->CSR & UINT32_C(0xFC000000);
    RCC->CSR |= 1U<<24; /* Capture and then clear reset flags for the next boot. */
#endif
#if THREE_BOARD_IP570_VENDOR_MATCH == 6
    MrMotionFfReset(&motion_ff); motion_ff_mv=0;
#endif
    g_mr.state=MR_WAIT_START;
    RCC->APB2ENR |= (1U<<3)|(1U<<2)|1U;
    GPIOB->BRR=(1U<<12)|(1U<<13);
    GPIOB->CRH=(GPIOB->CRH&~0x00ff0000U)|0x00220000U;
    GPIOB->CRL=(GPIOB->CRL&~0xf0U)|0x20U;
    GPIOB->BRR=1U<<1;
    if (!clock_init()) { g_mr.fault=MR_CLOCK_ERROR; g_mr.state=MR_FAULT; return -1; }
    RCC->APB1ENR |= (1U<<28)|(1U<<27);
    PWR->CR |= 1U<<8;
    boot_id=(BKP->DR1==0x4d52U)?((uint32_t)BKP->DR3<<16)|BKP->DR2:0;
    ++boot_id;
    if (boot_id>0xffffffffU) { stop(MR_SEQUENCE_ERROR); return -1; }
    BKP->DR1=0x4d52U; BKP->DR2=(uint16_t)boot_id; BKP->DR3=(uint16_t)(boot_id>>16);
    PWR->CR &= ~(1U<<8);
    RCC->AHBENR |= 1U;
    RCC->APB2ENR |= (1U<<12)|(1U<<11)|(1U<<9);
#if THREE_BOARD_IP570_DRIVE
    RCC->APB2ENR |= 1U<<10;
#endif
    RCC->APB1ENR |= (1U<<0)|(1U<<1)|(1U<<2)|(1U<<17);
    AFIO->MAPR=(4U<<24)|1U; /* Disable JTAG and SWD, remap SPI1. */
    GPIOA->BSRR=1U<<15;
    GPIOA->CRH=(GPIOA->CRH&~0xff0U)|0x4b0U; /* USART1 PA9 TX / PA10 RX. */
    GPIOA->CRH=(GPIOA->CRH&~0xff000000U)|0x28000000U;
    GPIOA->BRR=1U<<14; /* PA14 pull-down. PA15 GPIO CS. */
    GPIOA->CRL &= ~(0xfU<<12); /* PA3 analog. */
    GPIOA->CRL=(GPIOA->CRL&~(0xfU<<20))|(8U<<20); /* PA5 stop key. */
    GPIOA->BSRR=1U<<5;
#if IP570_LOCAL_EXPERIMENT
    GPIOB->CRL=(GPIOB->CRL&~0xfffff000U)|0x44444000U; /* SPI pins idle, PB6/7 encoder. */
#else
    /* Only PB3 SCK and PB5 MOSI change AF push-pull speed. PA15 CS stays at 2 MHz. */
#if LIVE52_MG_GPIO10
    GPIOB->CRL=(GPIOB->CRL&~0xfffff000U)|0x44949000U; /* 10 MHz */
#else
    GPIOB->CRL=(GPIOB->CRL&~0xfffff000U)|0x44b4b000U; /* 50 MHz */
#endif
#endif
    TIM4->CR1=0; TIM4->DIER=0; TIM4->PSC=0; TIM4->ARR=65535;
    TIM4->CCMR1=0x3131; TIM4->SMCR=3; TIM4->CCER=0;
    TIM4->EGR=1; encoder_origin_init(); TIM4->SR=0; TIM4->CR1=1;
    TIM3->CR1=0; TIM3->PSC=0; TIM3->ARR=7199; TIM3->CCR4=0;
    TIM3->CCMR2=(6U<<12)|(1U<<11); TIM3->CCER=0;
#if THREE_BOARD_IP570_DRIVE
    /* Internal OC1 in PWM mode 2: OC1REF rises at the sample phase.
     * CH4 still drives the bridge. CH1 has no pin output. */
    TIM3->CCR1=MR_ANGLE_PHASE_US*MR_PWM_TICKS_PER_US;
    TIM3->CCMR1=7U<<4;
    TIM3->CR2=4U<<4; /* TRGO = OC1REF. */
    TIM3->EGR=1; TIM3->SR=0;
#else
    TIM3->EGR=1; TIM3->SR=0; TIM3->CR1=0x81;
#endif
    TIM2->CR1=0; TIM2->PSC=71; TIM2->ARR=65535;
    TIM2->EGR=1; TIM2->CNT=0; TIM2->SR=0; TIM2->DIER=0; TIM2->CR1=1;
#if !IP570_LOCAL_EXPERIMENT
    SPI1->CR1=(1U<<9)|(1U<<8)|(LIVE52_MOTOR_BR<<3)|(1U<<2)|(1U<<6);
    DMA1_Channel2->CPAR=(uint32_t)&SPI1->DR;
    DMA1_Channel3->CPAR=(uint32_t)&SPI1->DR;
#else
    RCC->APB2ENR |= 1U<<14; /* Report ADC startup faults over COM14. */
    USART1->BRR=625; USART1->CR1=(1U<<13)|(1U<<3)|(1U<<2); /* 115200. */
#endif
    if (!adc_init()) { return -1; }
    /* Stabilization after powering ADC, before triggering conversions. */
    for (i=0; i<7200; ++i) { __NOP(); }
#if !IP570_LOCAL_EXPERIMENT
    RCC->APB2ENR |= 1U<<14; /* USART1 clock for the USB-UART bridge. */
    USART1->BRR=625; USART1->CR1=(1U<<13)|(1U<<3)|(1U<<2); /* 115200. */
#endif
    AFIO->EXTICR[1] &= ~(0xfU<<4); /* PA5 local stop. */
    AFIO->EXTICR[3] &= ~(0xfU<<8); /* PA14 READY. */
#if IP570_LOCAL_EXPERIMENT
    EXTI->IMR=1U<<5; /* This target has no Gateway READY/SPI session. */
#else
    EXTI->IMR=(1U<<5)|(1U<<14);
#endif
    EXTI->RTSR=1U<<14; EXTI->FTSR=1U<<5;
    EXTI->PR=(1U<<5)|(1U<<14);
    NVIC_SetPriorityGrouping(3); /* All four implemented priority bits preempt. */
    irq_init(TIM2_IRQn,0);
    irq_init(EXTI9_5_IRQn,0);
    irq_init(TIM1_UP_IRQn,1);
    irq_init(TIM3_IRQn,1);
    irq_init(DMA1_Channel1_IRQn,2);
    irq_init(DMA1_Channel2_IRQn,2);
    irq_init(DMA1_Channel3_IRQn,2);
    irq_init(EXTI15_10_IRQn,2);
    TIM1->CR1=0; TIM1->PSC=71; TIM1->ARR=MR_PERIOD_US-1;
    TIM1->RCR=0; TIM1->EGR=1; TIM1->SR=0; TIM1->DIER=1;
    TIM1->CR1=1;
    hello_due=1;
#if THREE_BOARD_IP570_DRIVE
    watchdog_init();
    TIM2->CCR3=(uint16_t)(now_us()+75U);
    /* TIM2 and TIM3 use the same timer clock. Start the hardware trigger
     * and anchor the DMA monitor to the same carrier cycle. */
    ADC1->CR2 |= 1U<<20;
    TIM2->CCR2=(uint16_t)(now_us()+MR_ANGLE_MONITOR_US);
    TIM3->CR1=0x81;
    TIM2->SR=0; TIM2->DIER=4U|8U;
#endif
#if IP570_LOCAL_EXPERIMENT
    g_mr.state=MR_IDLE;
#endif
    return 0;
}
#if THREE_BOARD_IP570_DRIVE && !IP570_SCHEDULE_REPLAY
static int adc_snapshot_into(volatile uint16_t *dst, uint16_t *age_out, uint16_t *spread_out)
{
    unsigned i, left, write_at, advanced, minimum=4095U, maximum=0U;
    uint16_t monitor=(uint16_t)(TIM2->CCR2-MR_ANGLE_INTERVAL_US);
    uint16_t last_trigger=(uint16_t)(monitor-(MR_ANGLE_MONITOR_US-MR_ANGLE_PHASE_US));
    if (angle_count<MR_ADC_WINDOW || supply_count<8U) { return 0; }
    if (elapsed(monitor)>MR_ANGLE_INTERVAL_US+50U) { return 0; }
    left=DMA1_Channel1->CNDTR;
    if (left>MR_ADC_RING) { return 0; }
    advanced=(angle_dma_left+MR_ADC_RING-left)%MR_ADC_RING;
    if (advanced>1U) { return 0; }
    last_trigger=(uint16_t)(last_trigger+advanced*MR_ANGLE_INTERVAL_US);
    write_at=(MR_ADC_RING-left)%MR_ADC_RING;
    /* Pin the DMA cursor. Copy completed samples before the producer wraps. */
    for (i=0;i<MR_ADC_WINDOW;++i) {
        uint16_t v=angle_ring[(write_at+MR_ADC_RING-MR_ADC_WINDOW+i)%MR_ADC_RING];
        dst[i]=v;
        if (v<minimum) { minimum=v; }
        if (v>maximum) { maximum=v; }
    }
    *age_out=(uint16_t)(elapsed(last_trigger)+(MR_ADC_WINDOW-1U)*MR_ANGLE_INTERVAL_US/2U-MR_ANGLE_ACQUIRE_US);
    *spread_out=(uint16_t)(maximum-minimum);
    if (elapsed(supply_started)>MR_SUPPLY_INTERVAL_US+200U) { return 0; }
    return 1;
}
static int adc_snapshot(void)
{
    uint16_t age=0, spread=0;
    if (!adc_snapshot_into(adc_samples, &age, &spread)) { return 0; }
    angle_age_us=age;
    angle_spread=spread;
    adc_done=1;
    return 1;
}
#endif
void TIM1_UP_IRQHandler(void)
{
    uint32_t key;
    if (!(TIM1->SR&1U)) { return; }
    /* Stop/deadline IRQs must not leave this handler resuming into MR_ADC
     * after they have latched MR_FAULT. Keep the short register setup atomic. */
    key=__get_PRIMASK(); __disable_irq();
    TIM1->SR=0xfffeU;
    ++heartbeat_ticks;
    if (waiting()) {
        if (heartbeat_ticks%5U==0) { hello_due=1; }
#if THREE_BOARD_IP570_DRIVE
        if (g_mr.state==MR_WAIT_START) {
            if (pre_adc) { adc_fail(11U); goto finished; }
            pre_tick=now_us(); pre_encoder=(uint16_t)TIM4->CNT;
#if IP570_SCHEDULE_REPLAY
            pre_state[0]=IP570_FIXTURE_Z1; pre_state[1]=IP570_FIXTURE_Z2;
            preview_tick=pre_tick;
            ++pre_count;
            if (!key_ready || key_preview_requested()) { preview_due=1; }
#else
            adc_done=0;
            if (!adc_snapshot()) { goto finished; }
            pre_adc=1;
#endif
        }
#endif
        goto finished;
    }
    ++g_mr.ticks;
    if (g_mr.state==MR_DONE || g_mr.state==MR_FAULT) { goto finished; }
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
    if (g_mr.state!=MR_IDLE || spi_active) {
        if (wl_missed_step && wl_stash_len < 2U && wl_consec_miss < MR_WIRELESS_MAX_CONSEC_MISS) {
            WlStashSlot *sl = &wl_stash[wl_stash_tail];
            uint16_t age = 0, spread = 0;
            if (!(GPIOA->IDR & (1U<<5)) && key_released) {
                stop(MR_LOCAL_STOP); goto finished;
            }
            sl->sample_tick = now_us();
            sl->encoder = (uint16_t)TIM4->CNT;
            sl->supply_mv = (uint16_t)((supply_sum * 36300U + 16384U) / 32768U);
            sl->adc_ok = (uint8_t)adc_snapshot_into(sl->samples, &age, &spread);
            sl->angle_age_us = age;
            sl->angle_spread = spread;
#if !LIVE52_BENCH && THREE_BOARD_IP570_DRIVE
            if (sl->supply_mv < 7000U || sl->supply_mv > 14000U) {
                stop(MR_RANGE_ERROR); goto finished;
            }
            if (sl->adc_ok) {
                /* Enforce +/-20 deg angle guard immediately on the exact 20 ms tick. */
                uint32_t ssum = 0; uint16_t slo = UINT16_MAX, shi = 0; unsigned si;
                for (si = 0U; si < MR_ADC_WINDOW; ++si) {
                    uint16_t sv = sl->samples[si];
                    ssum += sv;
                    if (sv < slo) { slo = sv; }
                    if (sv > shi) { shi = sv; }
                }
                ssum -= (uint32_t)shi + (uint32_t)slo;
                {
                    const int32_t sn = (int32_t)(MR_ADC_WINDOW - 2U);
                    const int32_t sdiv = 1000000 * sn;
                    int64_t ssc = ((int32_t)MR_ANGLE_ZERO * sn - (int32_t)ssum) * MR_ANGLE_Q16_NUMERATOR;
                    int32_t sang = (int32_t)((ssc + (ssc < 0 ? -sdiv/2 : sdiv/2)) / sdiv);
                    if (sang > MR_DRIVE_ANGLE_LIMIT_Q16 || sang < -MR_DRIVE_ANGLE_LIMIT_Q16) {
                        stop(MR_CAPTURE_ERROR); goto finished;
                    }
                }
            }
#endif
            wl_stash_tail = (uint8_t)((wl_stash_tail + 1U) & 1U);
            ++wl_stash_len;
            ++wl_stashed_cnt;
            goto finished;
        }
        stop(MR_OVERRUN); goto finished;
    }
    wl_missed_step = 0; wl_boundary_armed = 0; wl_step_stashed = 0;
#else
    if (g_mr.state!=MR_IDLE || spi_active) { stop(MR_OVERRUN); goto finished; }
#endif
#if !IP570_LOCAL_EXPERIMENT
    if (!(GPIOA->IDR&(1U<<5))
#if THREE_BOARD_IP570_DRIVE
        && key_released
#endif
        ) { stop(MR_LOCAL_STOP); goto finished; }
#endif
    {
        uint16_t sample=now_us();
#if MR_LONG_RUN
        if (step) {
            unsigned interval=(uint16_t)(sample-g_mr.records[(step-1U)%MR_RECORD_STEPS].sample_tick);
            if (interval<g_mr.min_interval_us) { g_mr.min_interval_us=interval; }
            if (interval>g_mr.max_interval_us) { g_mr.max_interval_us=interval; }
        }
        g_mr.active_step=step;
        if (step>=MR_RECORD_STEPS) { ++g_mr.overwritten_rows; }
        CURRENT_RECORD.ready_tick=CURRENT_RECORD.y_sent=CURRENT_RECORD.result_done=CURRENT_RECORD.boundary_tick=0;
        CURRENT_RECORD.requested_u_q32=0;
        CURRENT_RECORD.applied_pwm=0;
        CURRENT_RECORD.supply_mv=0;
        CURRENT_RECORD.fault=0;
#endif
        CURRENT_RECORD.step=step;
        CURRENT_RECORD.sample_tick=sample;
        CURRENT_RECORD.encoder=(uint16_t)TIM4->CNT;
    }
    TIM2->DIER &= ~2U; TIM2->SR=0xfffdU;
#if THREE_BOARD_IP570_DRIVE
    TIM2->CCR1=(uint16_t)(CURRENT_RECORD.sample_tick+MR_COMMAND_DEADLINE_US);
#else
    TIM2->CCR1=(uint16_t)(CURRENT_RECORD.sample_tick+MR_DEADLINE_US);
#endif
    TIM2->DIER |= 2U;
    adc_done=0; boundary_done=0;
#if IP570_SCHEDULE_REPLAY
    CURRENT_RECORD.adc_done=now_us();
    CURRENT_RECORD.supply_mv=IP570_FIXTURE_SUPPLY_MV;
    supply_raw_mv=IP570_FIXTURE_SUPPLY_MV;
    adc_done=1;
#elif THREE_BOARD_IP570_DRIVE
    if (!adc_snapshot()) { adc_fail(10U); goto finished; }
    CURRENT_RECORD.adc_done=now_us();
    CURRENT_RECORD.supply_mv=(supply_sum*36300U+16384U)/32768U;
#else
    DMA1_Channel1->CCR=0; DMA1->IFCR=0xf;
    DMA1_Channel1->CNDTR=10;
    DMA1_Channel1->CCR=(1U<<12)|(1U<<10)|(1U<<8)|(1U<<7)|(1U<<3)|(1U<<1)|1U;
    (void)ADC1->DR;
    ADC1->CR2 |= (1U<<1)|(1U<<22);
#endif
    g_mr.state=MR_ADC;
finished:
    __set_PRIMASK(key);
}
void TIM2_IRQHandler(void)
{
    uint32_t flags=TIM2->SR & TIM2->DIER;
    if (flags & 2U) {
        TIM2->SR=0xfffdU;
#if THREE_BOARD_IP570_DRIVE
        if (g_mr.state==MR_WAIT_APPLY) {
            unsigned age=elapsed(CURRENT_RECORD.sample_tick);
#if !IP570_SCHEDULE_REPLAY
            int32_t pwm;
#endif
#if LIVE52_BENCH
            if ((TIM3->CCER&(1U<<12)) || TIM3->CCR4 ||
                (GPIOB->ODR&((1U<<1)|(1U<<12)|(1U<<13)))) {
                stop(MR_RANGE_ERROR); return;
            }
#endif
            if (age<MR_APPLY_US || age>MR_BOUNDARY_LATEST_US) {
                stop(MR_APPLY_TIMEOUT);
                return;
            }
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
            TIM2->CCR1=(uint16_t)(CURRENT_RECORD.sample_tick+(wl_missed_step?MR_WIRELESS_DRAIN_US:MR_ACK_DEADLINE_US));
#else
            TIM2->CCR1=(uint16_t)(CURRENT_RECORD.sample_tick+MR_ACK_DEADLINE_US);
#endif
#if IP570_SCHEDULE_REPLAY
            CURRENT_RECORD.applied_pwm=IP570_FIXTURE_PWM(step);
            CURRENT_RECORD.boundary_tick=now_us();
            boundary_done=1;
            g_mr.state=MR_WAIT_BOUNDARY;
#else
            pwm=pending_pwm;
            /* Keep the previous duty until the scheduled transition. Blank the
             * bridge until the carrier latches the new compare value. */
            TIM3->CCER &= ~(1U<<12);
            GPIOB->CRL=(GPIOB->CRL&~0xf0U)|0x20U;
            GPIOB->BRR=1U<<1;
#if LIVE52_BENCH
            (void)pwm;
            motor_zero();
#else
            TIM3->CCR4=(uint32_t)(pwm<0?-pwm:pwm);
#endif
            g_mr.state=MR_WAIT_BOUNDARY;
            TIM3->SR=0xfffeU; TIM3->DIER=1;
#endif
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
        } else if (!wl_missed_step && (g_mr.state==MR_WAIT_RESULT || g_mr.state==MR_READ_RESULT)) {
            ++wl_consec_miss; ++wl_total_misses;
            if (wl_consec_miss > wl_max_consec_miss) { wl_max_consec_miss = wl_consec_miss; }
            if (wl_consec_miss >= MR_WIRELESS_MAX_CONSEC_MISS) {
                stop(MR_COMMAND_TIMEOUT); return;
            }
            wl_missed_step = 1;
            pending_pwm = 0;
            if (elapsed(CURRENT_RECORD.sample_tick) < MR_APPLY_US - 20U) {
                TIM2->CCR1 = (uint16_t)(CURRENT_RECORD.sample_tick + MR_APPLY_US);
            } else {
                while (elapsed(CURRENT_RECORD.sample_tick) < MR_APPLY_US) {}
                if (elapsed(CURRENT_RECORD.sample_tick) > MR_BOUNDARY_LATEST_US) {
                    stop(MR_APPLY_TIMEOUT); return;
                }
                TIM2->CCR1 = (uint16_t)(CURRENT_RECORD.sample_tick + MR_WIRELESS_DRAIN_US);
                TIM3->CCER &= ~(1U<<12);
                GPIOB->CRL = (GPIOB->CRL & ~0xf0U) | 0x20U;
                GPIOB->BRR = 1U<<1;
                motor_zero();
                wl_boundary_armed = 1;
                TIM3->SR = 0xfffeU; TIM3->DIER = 1;
            }
        } else if (wl_missed_step && !wl_boundary_armed && !boundary_done &&
                   (g_mr.state==MR_ADC || g_mr.state==MR_SEND_Y ||
                    g_mr.state==MR_WAIT_RESULT || g_mr.state==MR_READ_RESULT)) {
            unsigned age = elapsed(CURRENT_RECORD.sample_tick);
#if LIVE52_BENCH
            if ((TIM3->CCER&(1U<<12)) || TIM3->CCR4 ||
                (GPIOB->ODR&((1U<<1)|(1U<<12)|(1U<<13)))) {
                stop(MR_RANGE_ERROR); return;
            }
#endif
            if (age < MR_APPLY_US || age > MR_BOUNDARY_LATEST_US) {
                stop(MR_APPLY_TIMEOUT); return;
            }
            pending_pwm = 0;
            TIM2->CCR1 = (uint16_t)(CURRENT_RECORD.sample_tick + MR_WIRELESS_DRAIN_US);
            TIM3->CCER &= ~(1U<<12);
            GPIOB->CRL = (GPIOB->CRL & ~0xf0U) | 0x20U;
            GPIOB->BRR = 1U<<1;
            motor_zero();
            wl_boundary_armed = 1;
            TIM3->SR = 0xfffeU; TIM3->DIER = 1;
#endif
        } else {
            stop(g_mr.state==MR_WAIT_BOUNDARY || g_mr.state==MR_SEND_ACK?MR_APPLY_TIMEOUT:MR_COMMAND_TIMEOUT);
        }
#else
        stop(MR_DEADLINE);
#endif
    }
#if THREE_BOARD_IP570_DRIVE
    if (g_mr.state==MR_FAULT) { return; }
    if (flags & 4U) {
        unsigned left=DMA1_Channel1->CNDTR;
        uint16_t due=(uint16_t)TIM2->CCR2;
        TIM2->SR=0xfffbU;
        /* The monitor runs after this conversion and before the next one. */
        {
            uint16_t age=elapsed(due);
            if (age>=50U) {
#if IP570_EXPERIMENT_D
                d_adc_monitor_age_us=age;
#endif
                adc_fail(5U);
                return;
            }
        }
        if (left>MR_ADC_RING || (angle_dma_left+MR_ADC_RING-left)%MR_ADC_RING!=1U) {
            adc_fail(6U); return;
        }
        if (angle_count<MR_ADC_WINDOW) { ++angle_count; }
        angle_dma_left=(uint16_t)left;
        TIM2->CCR2=(uint16_t)(due+MR_ANGLE_INTERVAL_US);
    }
    if (flags & 8U) {
        uint16_t due=(uint16_t)TIM2->CCR3;
        TIM2->SR=0xfff7U;
        if (elapsed(due)>=MR_SUPPLY_INTERVAL_US) { adc_fail(7U); return; }
        if (supply_triggered) {
            unsigned raw;
            if (!(ADC2->SR&2U)) { adc_fail(8U); return; }
            raw=ADC2->DR&4095U;
#if LIVE52_BENCH
            /* Preserve ADC and DMA traffic on USB power. 1354 counts = 12 V. */
            raw=1354U;
#endif
            supply_raw_mv=(uint16_t)((raw*36300U+2048U)/4096U);
            /* 新鲜原始电压用于运行保护，八点均值用于 PWM 和回执。 */
#if IP570_LOCAL_EXPERIMENT
            if (open_b_running &&
#else
            if ((g_mr.state==MR_WAIT_APPLY || (g_mr.state>=MR_IDLE && g_mr.state<=MR_SEND_ACK)) &&
#endif
                (raw*36300U<7000U*4096U || raw*36300U>14000U*4096U)) {
                stop(MR_RANGE_ERROR); return;
            }
            supply_sum-=supply_ring[supply_index];
            supply_ring[supply_index]=(uint16_t)raw;
            supply_sum+=raw;
            supply_index=(supply_index+1U)%8U;
            if (supply_count<8U) { ++supply_count; }
        }
        ADC2->SR=0; ADC2->CR2 |= 1U<<22;
        supply_started=now_us(); supply_triggered=1;
        TIM2->CCR3=(uint16_t)(due+MR_SUPPLY_INTERVAL_US);
    }
#endif
}
void DMA1_Channel1_IRQHandler(void)
{
    uint32_t flags=DMA1->ISR&0xfU;
    DMA1->IFCR=0xf;
    if (flags&8U) { adc_fail(9U); return; }
#if !THREE_BOARD_IP570_DRIVE
    if (flags&2U) {
        ADC1->CR2 &= ~(1U<<1);
        DMA1_Channel1->CCR=0;
#if THREE_BOARD_IP570_DRIVE
        if (!pre_adc)
#endif
        { CURRENT_RECORD.adc_done=now_us(); }
        adc_done=1;
    }
#endif
}
void DMA1_Channel2_IRQHandler(void)
{
    uint32_t flags=DMA1->ISR&0xf0U;
#if LIVE52_GUARD
    /* Freeze DMA error flags before the write-one-to-clear operation. */
    if (flags&0x80U) { stop(MR_SPI_ERROR); }
    DMA1->IFCR=0xf0;
    if (flags&0x80U) { return; }
#else
    DMA1->IFCR=0xf0;
    if (flags&0x80U) { stop(MR_SPI_ERROR); return; }
#endif
    if (flags&0x20U) { dma_finished=1; }
}
void DMA1_Channel3_IRQHandler(void)
{
#if LIVE52_GUARD
    stop(MR_SPI_ERROR);
    DMA1->IFCR=0xf00U;
#else
    DMA1->IFCR=0xf00U;
    stop(MR_SPI_ERROR); /* Only transfer-error interrupt enabled on TX. */
#endif
}
void EXTI15_10_IRQHandler(void)
{
    if (EXTI->PR&(1U<<14)) {
        EXTI->PR=1U<<14;
        ++g_mr.ready_edges;
        if (step<MR_MAX_STEPS) { CURRENT_RECORD.ready_tick=now_us(); }
    }
}
void EXTI9_5_IRQHandler(void)
{
    if (EXTI->PR&(1U<<5)) {
        EXTI->PR=1U<<5;
#if IP570_LOCAL_EXPERIMENT
        if (open_b_running && key_released) { stop(MR_LOCAL_STOP); }
        else if (open_b_listening && key_released && !open_b_key_pending) {
            open_b_key_tick=now_us();
            open_b_key_pending=1;
        }
#elif THREE_BOARD_IP570_DRIVE
        if (g_mr.state==MR_WAIT_START) {
            if (key_request && key_released) { stop(MR_LOCAL_STOP); }
            else if (key_ready && key_released) { key_edge_at=now_us(); key_edge=1; }
        } else if (key_released) { stop(MR_LOCAL_STOP); }
#else
        stop(MR_LOCAL_STOP);
#endif
    }
}
void TIM3_IRQHandler(void)
{
    uint32_t key=__get_PRIMASK();
    /* Never resume PWM enabling after a higher-priority stop has latched. */
    __disable_irq();
    if (TIM3->SR&1U) {
        TIM3->SR=0xfffeU; TIM3->DIER=0;
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
        if (!IP570_SCHEDULE_REPLAY && (g_mr.state==MR_WAIT_BOUNDARY || (wl_missed_step && wl_boundary_armed && !boundary_done))) {
#else
        if (!IP570_SCHEDULE_REPLAY && g_mr.state==MR_WAIT_BOUNDARY) {
#endif
#if THREE_BOARD_IP570_DRIVE
            int32_t pwm=pending_pwm;
            if (elapsed(CURRENT_RECORD.sample_tick)>MR_BOUNDARY_LATEST_US) {
                stop(MR_APPLY_TIMEOUT);
                __set_PRIMASK(key);
                return;
            }
#if LIVE52_BENCH
            /* No pin remap or bridge enable in this binary. The actual
             * carrier interrupt still defines the virtual application time. */
            motor_zero();
#else
#if IP570_LOCAL_EXPERIMENT
            if (pwm==0) { motor_zero(); }
            else
#elif defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
            if (wl_missed_step && pwm==0) { motor_zero(); }
            else
#endif
            {
                if (pwm<0) { GPIOB->BSRR=1U<<12; GPIOB->BRR=1U<<13; }
                else { GPIOB->BRR=1U<<12; GPIOB->BSRR=1U<<13; }
                GPIOB->CRL=(GPIOB->CRL&~0xf0U)|0xb0U;
                TIM3->CCER |= 1U<<12;
            }
#endif
            CURRENT_RECORD.applied_pwm=pwm;
#endif
            CURRENT_RECORD.boundary_tick=now_us();
            boundary_done=1; /* CC4 update boundary in drive mode, virtual boundary otherwise. */
        }
    }
    __set_PRIMASK(key);
}
#if THREE_BOARD_IP570_DRIVE
#if !IP570_SCHEDULE_REPLAY
static unsigned adc_score(const MrAdcWindow *window, unsigned kind)
{
    if (kind==0U) { return window->spread; }
    return (unsigned)(window->delta_q16<0?-window->delta_q16:window->delta_q16);
}

static void save_adc_window(void)
{
    MrAdcWindow *window=&adc_tail[step%MR_RECORD_STEPS];
    unsigned i, kind;
    for (i=0;i<MR_ADC_WINDOW;++i) { window->samples[i]=adc_samples[i]; }
    window->row=step+1U;
    window->tick=CURRENT_RECORD.sample_tick;
    window->age_us=angle_age_us;
    window->spread=angle_spread;
    window->angle_q16=CURRENT_RECORD.y_angle;
    window->supply_mv=CURRENT_RECORD.supply_mv;
    window->previous_pwm=step?(int16_t)g_mr.records[(step-1U)%MR_RECORD_STEPS].applied_pwm:0;
    window->delta_q16=step?window->angle_q16-adc_tail[(step-1U)%MR_RECORD_STEPS].angle_q16:0;
    adc_rows=step+1U;
    for (kind=0;kind<2U;++kind) {
        MrAdcWindow *peaks=adc_peaks[kind];
        unsigned score=adc_score(window,kind), weakest=0;
        if (score<=(kind==0U?MR_ADC_EVENT_SPREAD:MR_ADC_EVENT_JUMP_Q16)) { continue; }
        ++adc_events[kind];
        for (i=1;i<MR_ADC_PEAKS;++i) {
            if (adc_score(&peaks[i],kind)<adc_score(&peaks[weakest],kind)) { weakest=i; }
        }
        if (score>adc_score(&peaks[weakest],kind)) { peaks[weakest]=*window; }
    }
}

#endif

static void adc_dump_poll(void)
{
    unsigned first=adc_rows>MR_RECORD_STEPS?adc_rows-MR_RECORD_STEPS:0U;
    unsigned tail_count=adc_rows-first;
    if (adc_line_pos==adc_line_len) {
        const MrAdcWindow *window;
        unsigned i;
        adc_line_pos=0;
        if (dump_index==0U) {
            adc_line_len=(unsigned)snprintf(adc_line,sizeof(adc_line),
                "ADC15,rows=%u,spread_gt_%u=%u,jump_gt_1deg=%u,zero=%d,fault=%lu,detail=%lu,period_us=%u,phase_us=%u\n"
                "kind,step,tick_us,window_age_us,spread,angle_q16,delta_q16,supply_mv,prev_pwm,adc0,adc1,adc2,adc3,adc4,adc5,adc6,adc7,adc8,adc9,adc10,adc11,adc12,adc13,adc14\n",
                adc_rows,MR_ADC_EVENT_SPREAD,adc_events[0],adc_events[1],MR_ANGLE_ZERO,
                (unsigned long)g_mr.fault,(unsigned long)adc_fault_detail,
                MR_ANGLE_INTERVAL_US,MR_ANGLE_PHASE_US);
            ++dump_index;
        } else {
            unsigned index=dump_index-1U;
            if (index>=tail_count) {
                /* Skip empty entries and peaks already included in the tail. */
                while (index-tail_count<2U*MR_ADC_PEAKS) {
                    unsigned peak=index-tail_count;
                    uint32_t row=adc_peaks[peak/MR_ADC_PEAKS][peak%MR_ADC_PEAKS].row;
                    if (row && row<=first) { break; }
                    ++index;
                }
            }
            if (index>=tail_count+2U*MR_ADC_PEAKS) {
                adc_line_len=(unsigned)snprintf(adc_line,sizeof(adc_line),"ADC END\n");
                adc_dump=2;
            } else {
                char kind='T';
                if (index<tail_count) { window=&adc_tail[(first+index)%MR_RECORD_STEPS]; }
                else {
                    unsigned peak=index-tail_count;
                    kind=peak<MR_ADC_PEAKS?'P':'J';
                    window=&adc_peaks[peak/MR_ADC_PEAKS][peak%MR_ADC_PEAKS];
                }
                adc_line_len=(unsigned)snprintf(adc_line,sizeof(adc_line),"%c,%lu,%u,%u,%u,%ld,%ld,%u,%d",
                    kind,(unsigned long)window->row,(unsigned)window->tick,
                    (unsigned)window->age_us,(unsigned)window->spread,(long)window->angle_q16,(long)window->delta_q16,
                    (unsigned)window->supply_mv,(int)window->previous_pwm);
                for (i=0;i<MR_ADC_WINDOW;++i) {
                    adc_line_len+=(unsigned)snprintf(adc_line+adc_line_len,sizeof(adc_line)-adc_line_len,
                        ",%u",(unsigned)window->samples[i]);
                }
                adc_line[adc_line_len++]='\n';
                dump_index=(uint16_t)(index+2U);
            }
        }
    }
    USART1->DR=(uint8_t)adc_line[adc_line_pos++];
    if (adc_dump==2 && adc_line_pos==adc_line_len) { adc_dump=0; }
}

static void timing_dump_poll(void)
{
    if (adc_line_pos==adc_line_len) {
        const volatile MrRecord *record;
#if MR_LONG_RUN
        uint32_t row=g_mr.active_step+1U;
#else
        uint32_t row=g_mr.state==MR_DONE?step:step+1U;
#endif
        unsigned sampled=g_mr.session && g_mr.ticks && row && row<=MR_MAX_STEPS;
        unsigned read_seen=sampled && timing.read_row==row;
        adc_line_pos=0;
#if MR_LONG_RUN
        if (adc_dump==7U) {
            /* Raw sample freezes on a fault. Bench samples are synthetic. */
            adc_line_len=(unsigned)snprintf(adc_line,sizeof(adc_line),
                "MT V bench=%u state=%lu fault=%lu mv=%u avg8=%lu samples=%u key=%u edges=%lu\n",
                (unsigned)LIVE52_BENCH,(unsigned long)g_mr.state,(unsigned long)g_mr.fault,
                (unsigned)supply_raw_mv,(unsigned long)((supply_sum*36300U+16384U)/32768U),
                (unsigned)supply_count,(unsigned)((GPIOA->IDR>>5)&1U),(unsigned long)g_mr.ready_edges);
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13 && !LIVE52_BENCH
            --adc_line_len;
            adc_line_len+=(unsigned)snprintf(adc_line+adc_line_len,sizeof(adc_line)-adc_line_len,
                " pos=%ld ang=%ld pre=%lu"
#if MR_STATIONARY_TAKEOVER
                " still=%u cretry=%u"
#endif
                "\n",
                (long)pre_position,(long)pre_angle,(unsigned long)pre_count
#if MR_STATIONARY_TAKEOVER
                ,(unsigned)pre_still,(unsigned)capture_retries
#endif
                );
#endif
            adc_dump=5U;
        } else if (adc_dump==6U) {
            adc_line_len=(unsigned)snprintf(adc_line,sizeof(adc_line),
                "MT RT links=%u hi=%lu lo=%lu n=%lu checked_us=%lu row=%lu ack_us=%lu boundary_us=%lu fault=%lu\n",
                (unsigned)LIVE52_FAST_LINKS,(unsigned long)(g_mr.session>>32),
                (unsigned long)(uint32_t)g_mr.session,(unsigned long)g_mr.count,
                (unsigned long)max_checked_us,(unsigned long)checked_row,
                (unsigned long)g_mr.max_ack_us,(unsigned long)g_mr.max_boundary_us,(unsigned long)g_mr.fault);
#if LIVE52_RETRY
            --adc_line_len; /* Replace the newline. */
            adc_line_len+=(unsigned)snprintf(adc_line+adc_line_len,sizeof(adc_line)-adc_line_len,
                " resent=%u last_resent=%u\n",resend_count,resent_row);
#endif
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
            --adc_line_len;
            adc_line_len+=(unsigned)snprintf(adc_line+adc_line_len,sizeof(adc_line)-adc_line_len,
                " wl_miss=%lu wl_cmax=%u wl_late=%lu wl_stash=%lu\n",
                (unsigned long)wl_total_misses,(unsigned)wl_max_consec_miss,
                (unsigned long)wl_max_late_us,(unsigned long)wl_stashed_cnt);
#endif
            adc_dump=5U;
        } else
#endif
        if (adc_dump==3U) {
            unsigned matched=timing.start_seen && timing.start_seq &&
                (timing.start_seq==timing.first_preview || timing.start_seq==timing.last_preview) &&
                timing.current_seq-timing.start_seq<=2U;
            uint16_t sent_tick=timing.start_seq==timing.first_preview?
                timing.first_preview_tick:timing.last_preview_tick;
            adc_line_len=(unsigned)snprintf(adc_line,sizeof(adc_line),
                "MT START session_hi=%lu session_lo=%lu first_seq=%lu first_tick=%u last_seq=%lu last_tick=%u seen=%u start_seq=%lu start_tick=%u current_seq=%lu key_seq=%lu sample_tick=%u age_us=%u reject=%u matched=%u preview_start_us=%u"
#if MR_STATIONARY_TAKEOVER
                " motion_start=1 retries=%u init_v_q16=%ld init_w_q16=%ld"
#endif
                "\n",
                (unsigned long)(timing.session>>32),(unsigned long)(uint32_t)timing.session,
                (unsigned long)timing.first_preview,(unsigned)timing.first_preview_tick,
                (unsigned long)timing.last_preview,(unsigned)timing.last_preview_tick,
                (unsigned)timing.start_seen,(unsigned long)timing.start_seq,(unsigned)timing.start_tick,
                (unsigned long)timing.current_seq,(unsigned long)timing.key_seq,(unsigned)timing.sample_tick,
                (unsigned)timing.sample_age,(unsigned)timing.reject,matched,
                matched?(unsigned)(uint16_t)(timing.start_tick-sent_tick):0U
#if MR_STATIONARY_TAKEOVER
                ,capture_retries,(long)takeover_velocity,(long)takeover_angular_velocity
#endif
                );
            adc_dump=4U;
        } else {
            record=&g_mr.records[sampled?(row-1U)%MR_RECORD_STEPS:0U];
            adc_line_len=(unsigned)snprintf(adc_line,sizeof(adc_line),
                "MT ROUND row=%lu sample_tick=%u read_seen=%u read_tick=%u read_valid=%u cmd_us=%u fault=%lu fault_tick=%u fault_phase=%u rx_left=%u tx_left=%u\n",
                (unsigned long)(sampled?row:0U),sampled?(unsigned)record->sample_tick:0U,
                read_seen,read_seen?(unsigned)timing.read_tick:0U,read_seen && timing.read_valid,
                read_seen?(unsigned)(uint16_t)(timing.read_tick-record->sample_tick):0U,
                (unsigned long)g_mr.fault,(unsigned)timing.fault_tick,(unsigned)timing.fault_phase,
                (unsigned)timing.rx_left,(unsigned)timing.tx_left);
            adc_dump=5U;
        }
        if (adc_line_len>=sizeof(adc_line)) { adc_line_len=sizeof(adc_line)-1U; }
    }
    USART1->DR=(uint8_t)adc_line[adc_line_pos++];
    if (adc_dump==5U && adc_line_pos==adc_line_len) { adc_dump=0; }
}
#endif
#if IP570_EXPERIMENT_B
#include "experiment_b.inc"
#endif
static void dump_poll(void)
{
    static const char hex[]="0123456789ABCDEF";
    uint8_t value;
    if (USART1->SR&(1U<<5)) {
        value=(uint8_t)USART1->DR;
#if LIVE52_BENCH
        /* This trigger does not exist in live images. Require all bridge
         * outputs to be inactive even for the motor-disabled test. */
        if (value=='!' && key_ready && key_released && !key_request &&
            g_mr.state==MR_WAIT_START && !(TIM3->CCER&(1U<<12)) && !TIM3->CCR4 &&
            !(GPIOB->ODR&((1U<<1)|(1U<<12)|(1U<<13)))) {
            key_request=1; key_after_count=pre_count; hello_due=1;
        }
#endif
#if IP570_EXPERIMENT_B
        b_command(value);
#endif
#if THREE_BOARD_IP570_DRIVE
        if (value=='A' && !adc_dump && !dump_active &&
            (g_mr.state==MR_FAULT || g_mr.state==MR_DONE)) {
            adc_dump=1; dump_index=0; adc_line_pos=adc_line_len=0;
        }
#if MR_LONG_RUN
        if (value=='V' && !adc_dump && !dump_active &&
            ((g_mr.state==MR_WAIT_START && !key_request) || g_mr.state==MR_FAULT || g_mr.state==MR_DONE)) {
            adc_dump=7U; adc_line_pos=adc_line_len=0;
        }
        if (value=='J' && !adc_dump && !dump_active &&
            (g_mr.state==MR_FAULT || g_mr.state==MR_DONE)) {
            adc_dump=6U; adc_line_pos=adc_line_len=0;
        }
#endif
        if (value=='T' && !adc_dump && !dump_active &&
            (g_mr.state==MR_FAULT || g_mr.state==MR_DONE)) {
            adc_dump=3U; adc_line_pos=adc_line_len=0;
        }
#if LIVE52_GUARD
        if (!adc_dump && !dump_active && value=='F' && g_mr.state==MR_FAULT) {
            dump_active=2; dump_index=0;
        }
#endif
        if (!adc_dump && value=='D' && (g_mr.state==MR_FAULT || g_mr.state==MR_DONE)) {
            dump_active=1; dump_index=0;
        }
#else
        if (value=='D' && (g_mr.state==MR_FAULT || g_mr.state==MR_DONE)) {
            dump_active=1; dump_index=0;
        }
#endif
    }
#if IP570_EXPERIMENT_B
    if (!dump_active && !adc_dump && b_uart_poll()) { return; }
#endif
#if THREE_BOARD_IP570_DRIVE
    if (adc_dump) {
        if (USART1->SR&(1U<<7)) {
            if (adc_dump>=3U) { timing_dump_poll(); }
            else { adc_dump_poll(); }
        }
        return;
    }
#endif
    if (!dump_active || !(USART1->SR&(1U<<7))) { return; }
#if LIVE52_GUARD
    if (dump_active==2U) {
        if (dump_index<sizeof(g_mr_failure)*2U) {
            value=((volatile uint8_t *)&g_mr_failure)[dump_index/2U];
            USART1->DR=hex[(dump_index&1U)?value&15U:value>>4];
            ++dump_index;
        } else {
            USART1->DR='\n'; dump_active=0;
        }
        return;
    }
#endif
    if (dump_index<sizeof(g_mr)*2U) {
        value=((volatile uint8_t *)&g_mr)[dump_index/2U];
        USART1->DR=hex[(dump_index&1U)?value&15U:value>>4];
        ++dump_index;
    } else {
        USART1->DR='\n'; dump_active=0;
    }
}
static void publish(enum MrState expected, enum MrState next)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    if (g_mr.state==(uint32_t)expected) { g_mr.state=next; }
    __set_PRIMASK(key);
}
static int32_t scale_measurement(int32_t counts, int64_t numerator)
{
    int64_t scaled=(int64_t)counts*numerator;
    return (int32_t)((scaled+(scaled<0?-500000:500000))/1000000);
}
static int32_t angle_measure(const volatile uint16_t *samples, uint32_t *mean_out)
{
    uint32_t sum=0;
    unsigned i;
#if THREE_BOARD_IP570_DRIVE
    uint16_t lo=UINT16_MAX, hi=0;
    const unsigned n=MR_ADC_WINDOW-2U;
    for (i=0;i<MR_ADC_WINDOW;++i) {
        uint16_t value=samples[i];
        sum+=value;
        if (value<lo) { lo=value; }
        if (value>hi) { hi=value; }
    }
    sum-=hi+lo;
    *mean_out=(sum+n/2U)/n; /* Legacy integer ADC field. */
    {
        int64_t scaled=((int32_t)MR_ANGLE_ZERO*(int32_t)n-(int32_t)sum)*MR_ANGLE_Q16_NUMERATOR;
        const int32_t divisor=1000000*(int32_t)n;
        return (int32_t)((scaled+(scaled<0?-divisor/2:divisor/2))/divisor);
    }
#else
    for (i=0;i<MR_ADC_WINDOW;++i) { sum+=samples[i]; }
    *mean_out=(sum+MR_ADC_WINDOW/2U)/MR_ADC_WINDOW;
    return scale_measurement(MR_ANGLE_ZERO-(int32_t)*mean_out,MR_ANGLE_Q16_NUMERATOR);
#endif
}
#if THREE_BOARD_IP570_DRIVE
static void prearm_poll(void)
{
#if !THREE_BOARD_IP570_BDF2
    static const int32_t j_gain[2][2]=IP570_OBSERVER_J_Q16;
    unsigned i;
#if !MR_STATIONARY_TAKEOVER
    static const int32_t ap[4][4]=IP570_PREARM_AP_Q16;
    int32_t measured[4],next[4];
#endif
#endif
    uint32_t mean;
    int32_t pos,angle;
    if (!pre_adc) { return; }
    if (elapsed(pre_tick)>=500U) { adc_fail(12U); pre_adc=0; return; }
    if (!adc_done) { return; }
    pre_adc=0; adc_done=0;
    position_counts+=(int16_t)(pre_encoder-last_encoder); last_encoder=pre_encoder;
    if (position_counts>65535 || position_counts< -65535 || pre_count==UINT32_MAX) { stop(MR_RANGE_ERROR); return; }
    pos=scale_measurement(-position_counts,MR_POSITION_Q16_NUMERATOR);
    angle=angle_measure(adc_samples,&mean);
    if (mean<=1052U) { angle-=411775; }
#if LIVE52_BENCH
    pos=angle=0;
    position_counts=0;
#endif
#if THREE_BOARD_IP570_BDF2
    {
        int64_t w=(int64_t)IP570_BDF2_WEIGHT_X_Q16*pos + (int64_t)IP570_BDF2_WEIGHT_ANGLE_Q16*angle;
        w=(w+(w<0?-32768:32768))/65536;
        if (w<INT32_MIN || w>INT32_MAX) { stop(MR_RANGE_ERROR); return; }
        /* The accepted preview is exactly one sample before the first round. */
        pre_state[1]=pre_count?pre_state[0]:(int32_t)w;
        pre_state[0]=(int32_t)w;
    }
#elif MR_STATIONARY_TAKEOVER
    {
        int32_t min_pos=pos, max_pos=pos, min_angle=angle, max_angle=angle;
        int64_t velocity=0, angular_velocity=0;
        still_samples[still_index][0]=pos;
        still_samples[still_index][1]=angle;
        still_index=(still_index+1U)%STILL_SAMPLES;
        if (still_count<STILL_SAMPLES) { ++still_count; }
        for (i=0U;i<still_count;++i) {
            int32_t x=still_samples[i][0], a=still_samples[i][1];
            if (x<min_pos) { min_pos=x; }
            if (x>max_pos) { max_pos=x; }
            if (a<min_angle) { min_angle=a; }
            if (a>max_angle) { max_angle=a; }
        }
        if (still_count>=TAKEOVER_MIN_SAMPLES) {
            unsigned oldest=(still_index+STILL_SAMPLES-TAKEOVER_MIN_SAMPLES)%STILL_SAMPLES;
            velocity=((int64_t)pos-still_samples[oldest][0])*25;
            angular_velocity=((int64_t)angle-still_samples[oldest][1])*25;
        }
        if (velocity<INT32_MIN || velocity>INT32_MAX ||
            angular_velocity<INT32_MIN || angular_velocity>INT32_MAX) {
            stop(MR_RANGE_ERROR); return;
        }
        takeover_velocity=(int32_t)velocity;
        takeover_angular_velocity=(int32_t)angular_velocity;
        /* The accepted preview is one 20 ms period before the first round.
         * Before motor enable, use a local kinematic extrapolation rather
         * than assuming that hand-held motion has zero speed. */
        takeover_position=pos+(int32_t)((velocity+(velocity<0?-25:25))/50);
        takeover_angle=angle+(int32_t)((angular_velocity+(angular_velocity<0?-25:25))/50);
        pre_still=(uint8_t)(still_count>=TAKEOVER_MIN_SAMPLES &&
            (int64_t)max_pos-min_pos<=MR_TAKEOVER_POSITION_SPAN_Q16 &&
            (int64_t)max_angle-min_angle<=MR_TAKEOVER_ANGLE_SPAN_Q16 &&
            min_angle>=-MR_TAKEOVER_ANGLE_Q16 && max_angle<=MR_TAKEOVER_ANGLE_Q16 &&
            velocity>=-MR_TAKEOVER_SPEED_Q16 && velocity<=MR_TAKEOVER_SPEED_Q16 &&
            angular_velocity>=-MR_TAKEOVER_ANGULAR_SPEED_Q16 &&
            angular_velocity<=MR_TAKEOVER_ANGULAR_SPEED_Q16 &&
            takeover_angle>=-MR_TAKEOVER_ANGLE_Q16 && takeover_angle<=MR_TAKEOVER_ANGLE_Q16);
        for (i=0U;i<2U;++i) {
            int64_t jy=(int64_t)j_gain[i][0]*takeover_position+(int64_t)j_gain[i][1]*takeover_angle;
            int64_t z=(i?takeover_angular_velocity:takeover_velocity)-(jy+(jy<0?-32768:32768))/65536;
            if (z<INT32_MIN || z>INT32_MAX) { stop(MR_RANGE_ERROR); return; }
            pre_state[i]=(int32_t)z;
        }
    }
#else
    if (!pre_count || angle-pre_angle>205887 || angle-pre_angle< -205887) {
        pre_velocity=pre_angular_velocity=0;
    } else {
        int32_t v=(pos-pre_position)*50, w=(angle-pre_angle)*50;
        if (pre_upright_count>=100U) {
            v=(int32_t)(((int64_t)v*2+(int64_t)pre_velocity*3)/5);
            w=(int32_t)(((int64_t)w*2+(int64_t)pre_angular_velocity*3)/5);
        }
        pre_velocity=v; pre_angular_velocity=w;
    }
    if (angle<MR_DRIVE_ANGLE_LIMIT_Q16 && angle> -MR_DRIVE_ANGLE_LIMIT_Q16) {
        if (pre_upright_count<100U) { ++pre_upright_count; }
    } else { pre_upright_count=0; }
    measured[0]=pos; measured[1]=pre_velocity; measured[2]=angle; measured[3]=pre_angular_velocity;
    for (i=0;i<4U;++i) {
        unsigned j;
        int64_t v=0;
        for (j=0;j<4U;++j) { v+=(int64_t)ap[i][j]*measured[j]; }
        v=(v+(v<0?-32768:32768))/65536;
        if (v<INT32_MIN || v>INT32_MAX) { stop(MR_RANGE_ERROR); return; }
        next[i]=(int32_t)v;
    }
    /* The selected preview is one sampling period before the first round. */
    for (i=0;i<2U;++i) {
        int64_t jy=(int64_t)j_gain[i][0]*next[0]+(int64_t)j_gain[i][1]*next[2];
        int64_t z=(int64_t)next[2U*i+1U]-(jy+(jy<0?-32768:32768))/65536;
        if (z<INT32_MIN || z>INT32_MAX) { stop(MR_RANGE_ERROR); return; }
        pre_state[i]=(int32_t)z;
    }
#endif
    pre_state[2]=pre_state[3]=0;
    pre_position=pos; pre_angle=angle; preview_tick=pre_tick;
    ++pre_count;
    /* 就绪后预采样继续留在 M，本次按键后的新预览才再次发送。 */
    if (!key_ready || key_preview_requested()) { preview_due=1; }
}
#if MR_STATIONARY_TAKEOVER
/* No measurement has left M. Withdraw the uncommitted session by sending
 * HELLO without its acknowledgment, so G restarts the existing handshake. */
static int first_sample_still(int32_t pos, int32_t angle)
{
    int64_t dx=(int64_t)pos-takeover_position, da=(int64_t)angle-takeover_angle;
    int64_t velocity=((int64_t)pos-pre_position)*50;
    int64_t angular_velocity=((int64_t)angle-pre_angle)*50;
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    if (g_mr.state!=MR_ADC) { __set_PRIMASK(key); return 0; }
    if (dx>=-MR_TAKEOVER_POSITION_ERROR_Q16 && dx<=MR_TAKEOVER_POSITION_ERROR_Q16 &&
        da>=-MR_TAKEOVER_ANGLE_ERROR_Q16 && da<=MR_TAKEOVER_ANGLE_ERROR_Q16 &&
        velocity>=-MR_TAKEOVER_SPEED_Q16 && velocity<=MR_TAKEOVER_SPEED_Q16 &&
        angular_velocity>=-MR_TAKEOVER_ANGULAR_SPEED_Q16 &&
        angular_velocity<=MR_TAKEOVER_ANGULAR_SPEED_Q16 &&
        angle>=-MR_TAKEOVER_ANGLE_Q16 && angle<=MR_TAKEOVER_ANGLE_Q16) {
        capture_check=capture_retry=0;
        __set_PRIMASK(key);
        return 1;
    }
    motor_zero();
    TIM2->DIER &= ~2U;
    TIM2->SR=0xfffdU;
    EXTI->IMR &= ~(1U<<14);
    adc_done=0;
    key_ready=0;
    key_request=capture_retry=hello_due=1;
    key_after_count=pre_count;
    capture_check=preview_due=pre_still=0;
    still_index=still_count=0;
    ++capture_retries;
    prepared_session=0;
    g_mr.session=0;
    g_mr.state=MR_WAIT_START;
    __set_PRIMASK(key);
    return 0;
}
#endif
#endif
#if IP570_EXPERIMENT_D
#include "experiment_d.inc"
#elif IP570_B_OPENLOOP
#include "experiment_b_openloop.inc"
#else
#if LIVE52_SHARED_RETRY
static int request_replay(uint8_t reason)
{
    if (resent_row==step+1U || elapsed(CURRENT_RECORD.sample_tick)>=MR_REPLAY_BEFORE_US) {
        return -1;
    }
    replay_reason=reason;
    read_stage=SEND_REPLAY;
    return 0;
}

/* 1: matched grant; 0: wait for another slot; -1: reject.
 * A corrupt RESULT must still drain the original one-way slot so G and
 * M agree on whether the same duplex transfer also had a corrupt READ. */
static int accept_command(void)
{
    uint8_t expected=(read_stage==FETCH_CONFIRM)?MR_CONFIRM:MR_RESULT;
    int64_t value;
#if LIVE52_BENCH
    if (resent_row!=step+1U &&
        ((expected==MR_RESULT && MR_INJECT_ROW(step,384U)) ||
         (expected==MR_CONFIRM && MR_INJECT_ROW(step,0U))) &&
        MrValid(rx,expected,g_mr.session,step)) {
        rx[MrFrameBytes(expected)-1U]^=1U;
    }
#endif
    if (expected==MR_CONFIRM && rx[MR_SHORT_TYPE]==MR_RESEND_READ) {
        if (!MrValid(rx,MR_RESEND_READ,g_mr.session,step) || MrGet64(rx+MR_DATA_OFFSET)!=0) {
            return -1;
        }
        return request_replay(MR_READ);
    }
    if (!MrValid(rx,expected,g_mr.session,step)) {
        /* Only the CRC may fail. Never use the damaged payload. */
        if (resent_row==step+1U || replay_reason || step>=MR_MAX_STEPS ||
#if LIVE52_MG1125
            rx[2]!=expected ||
#else
            rx[2]!=MR_MODE_BYTE || rx[3]!=expected || MrGet64(rx+4)!=g_mr.session ||
#endif
            ((unsigned)rx[0]|(unsigned)rx[1]<<8)!=step ||
            elapsed(CURRENT_RECORD.sample_tick)>=MR_REPLAY_BEFORE_US) { return -1; }
        if (expected==MR_CONFIRM) { return request_replay(MR_CONFIRM); }
        replay_reason=MR_RESULT;
    } else {
        value=(int64_t)MrGet64(rx+MR_DATA_OFFSET);
        if (value< -MR_U_LIMIT_Q32 || value>MR_U_LIMIT_Q32) {
            stop(MR_RANGE_ERROR); return 0;
        }
        /* All CRC-valid copies, including an earlier grant, must agree. */
        if (have_candidate && value!=candidate) { return -1; }
        if (expected==MR_CONFIRM && !replay_reason) { return have_candidate?1:-1; }
        candidate=value;
        have_candidate=1;
        if (expected==MR_CONFIRM) { return request_replay(MR_RESULT); }
    }
    result_ready.tracking=0;
    read_stage=WAIT_CONFIRM;
    return 0;
}
#endif

void MrPoll(void)
{
    uint32_t key, sum, i;
#if !IP570_SCHEDULE_REPLAY
    uint32_t mean;
    int32_t delta;
#endif
    int64_t u;
    uint64_t offered;
#if THREE_BOARD_IP570_DRIVE
    watchdog_refresh();
    key_poll();
    prearm_poll();
#endif
    dump_poll();
    if (g_mr.state==MR_FAULT && g_mr.fault==MR_LOCAL_STOP) { return; }
    finish_spi();
    if (waiting()) {
        if (hello_active && spi_done) {
            spi_done=0; hello_active=0;
            offered=MrGet64(rx+8);
            if (offered && MrGet64(rx+32)==boot_id &&
                (MrValid(rx,MR_PREPARED,offered,0) || MrValid(rx,MR_ARMED,offered,0))) {
#if THREE_BOARD_IP570_DRIVE
                if (prepared_session!=offered || rx[3]!=MR_ARMED) {
                    key_edge=0;
#if MR_STATIONARY_TAKEOVER
                    if (!capture_retry) { key_request=0; }
#else
                    key_request=0;
#endif
                }
                key_ready=(uint8_t)(rx[3]==MR_ARMED && g_mr.state==MR_WAIT_START);
#endif
                prepared_session=offered;
            } else if (prepared_session && offered==prepared_session &&
#if THREE_BOARD_IP570_DRIVE
                       key_request &&
#endif
                       MrGet64(rx+32)==boot_id && MrValid(rx,MR_START,offered,0)) {
#if THREE_BOARD_IP570_DRIVE
                if (g_mr.state!=MR_WAIT_START) { return; }
#endif
                /* 清记录时允许 150 us 采样中断运行，随后重新核对接管快照。 */
                for (i=0;i<MR_RECORD_STEPS;++i) {
                    volatile uint8_t *record=(volatile uint8_t *)&g_mr.records[i];
                    for (sum=0;sum<sizeof(MrRecord);++sum) { record[sum]=0; }
                }
                key=__get_PRIMASK(); __disable_irq();
#if THREE_BOARD_IP570_DRIVE
                timing.session=offered;
                timing.start_seen=1;
                timing.start_seq=MrGet32(rx+40);
                timing.start_tick=last_cs;
                timing.current_seq=pre_count;
                timing.key_seq=key_after_count;
                timing.sample_tick=preview_tick;
                timing.sample_age=elapsed(preview_tick);
                timing.reject=(uint8_t)((pre_adc?1U:0U)|(pre_count<2U?2U:0U)|
                    (pre_count<=key_after_count?4U:0U)|(timing.sample_age>=MR_PERIOD_US?8U:0U)|
                    (timing.start_seq!=pre_count?16U:0U));
#if MR_STATIONARY_TAKEOVER
                if (!timing.reject && !key_preview_requested()) { timing.reject=32U; }
#endif
                if (timing.reject) {
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13 && MR_STATIONARY_TAKEOVER
                    if (pre_count>=2U && pre_count>key_after_count &&
                        (timing.reject & ~(1U|8U|16U|32U))==0U &&
                        timing.start_seq<=pre_count && (pre_count-timing.start_seq)<=3U) {
                        /* Wireless SeedInitial crossed a 20 ms prearm tick or hand moved:
                         * withdraw uncommitted session and retry just like first_sample_still(). */
                        motor_zero();
                        key_ready=0;
                        key_request=capture_retry=hello_due=1;
                        key_after_count=pre_count;
                        capture_check=preview_due=pre_still=0;
                        still_index=still_count=0;
                        ++capture_retries;
                        prepared_session=0;
                        g_mr.session=0;
                        g_mr.state=MR_WAIT_START;
                        __set_PRIMASK(key);
                        return;
                    }
#endif
                    stop(MR_SEQUENCE_ERROR); __set_PRIMASK(key); return;
                }
#endif
#if THREE_BOARD_IP570_DRIVE
                if (g_mr.state==MR_WAIT_START) {
#else
                if (waiting()) {
#endif
                    g_mr.session=offered; g_mr.count=g_mr.fault=g_mr.frame_errors=0;
#if MR_LONG_RUN
                    g_mr.profile=MR_WIRE_PROFILE; g_mr.run_steps=MR_MAX_STEPS;
                    g_mr.ticks=g_mr.ready_edges=0;
                    g_mr.max_ack_us=g_mr.max_boundary_us=g_mr.max_interval_us=g_mr.overwritten_rows=0;
                    g_mr.min_interval_us=UINT32_MAX; g_mr.active_step=UINT32_MAX;
                    dump_active=0;
#endif
#if THREE_BOARD_IP570_DRIVE
                    max_checked_us=checked_row=0;
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
                    wl_missed_step=wl_boundary_armed=wl_consec_miss=wl_max_consec_miss=wl_step_stashed=0;
                    wl_stash_head=wl_stash_tail=wl_stash_len=0;
                    wl_total_misses=wl_max_late_us=wl_stashed_cnt=0;
#endif
#if LIVE52_RETRY
                    resent_row=resend_count=0;
#endif
                    adc_rows=adc_events[0]=adc_events[1]=0;
#endif
                    step=0; spi_done=0; boundary_done=0;
#if THREE_BOARD_IP570_VENDOR_MATCH == 6
                    MrMotionFfReset(&motion_ff); motion_ff_mv=0;
#endif
#if MR_LOW_SPEED_COMP
                    memset(&low_speed,0,sizeof(low_speed));
#endif
                    motor_zero();
#if THREE_BOARD_IP570_DRIVE
#if MR_STATIONARY_TAKEOVER
                    capture_check=1;
#endif
                    key_ready=key_request=key_edge=0;
#endif
#if !THREE_BOARD_IP570_DRIVE
                    last_encoder=(uint16_t)TIM4->CNT;
                    position_counts=(int16_t)(last_encoder-MR_POSITION_ZERO);
#else
                    preview_due=0;
#endif
#if !THREE_BOARD_IP570_DRIVE
                    ADC1->CR2=1U|(1U<<8)|(7U<<17)|(1U<<20);
#endif
                    EXTI->PR=1U<<14; EXTI->IMR |= 1U<<14;
#if !THREE_BOARD_IP570_DRIVE
                    TIM1->CNT=0; TIM1->SR=0xfffeU;
#endif
                    g_mr.state=MR_IDLE;
                }
                __set_PRIMASK(key);
            }
        }
        if (waiting() && hello_due && !spi_active &&
            (!have_cs || elapsed(last_cs)>=100U)) {
            enum MrState current=(enum MrState)g_mr.state;
            hello_due=0;
            hello_active=(uint8_t)begin_spi(MR_HELLO,current,current);
        }
#if THREE_BOARD_IP570_DRIVE
        if (g_mr.state==MR_WAIT_START && !spi_active && (!have_cs || elapsed(last_cs)>=100U)) {
            if (preview_due && prepared_session && pre_count>=2U) {
                preview_due=0; hello_active=(uint8_t)begin_spi(MR_PREVIEW,MR_WAIT_START,MR_WAIT_START);
            } else if (key_request && elapsed(last_cs)>=1000U) {
                hello_active=(uint8_t)begin_spi(MR_HELLO,MR_WAIT_START,MR_WAIT_START);
            }
        }
#endif
    } else if (g_mr.state==MR_ADC && adc_done) {
#if IP570_SCHEDULE_REPLAY
        int32_t position, angle;
        Ip570FixtureMeasurement(step,&position,&angle);
        CURRENT_RECORD.y_position=position;
        CURRENT_RECORD.y_angle=angle;
        publish(MR_ADC,MR_SEND_Y);
#else
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
        if (elapsed(wl_step_stashed ? CURRENT_RECORD.adc_done : CURRENT_RECORD.sample_tick)>=500U) { adc_fail(12U); }
#else
        if (elapsed(CURRENT_RECORD.sample_tick)>=500U) { adc_fail(12U); }
#endif
        else {
#if THREE_BOARD_IP570_DRIVE
            if (CURRENT_RECORD.supply_mv<7000U || CURRENT_RECORD.supply_mv>14000U) {
                stop(MR_RANGE_ERROR); return;
            }
#endif
            delta=(int16_t)(CURRENT_RECORD.encoder-last_encoder);
            last_encoder=CURRENT_RECORD.encoder;
            position_counts+=delta;
            if (position_counts>65535 || position_counts< -65535) { stop(MR_RANGE_ERROR); }
            else {
                CURRENT_RECORD.y_angle=angle_measure(adc_samples,&mean);
                CURRENT_RECORD.adc=(uint16_t)mean;
                CURRENT_RECORD.y_position=scale_measurement(-position_counts,MR_POSITION_Q16_NUMERATOR);
#if LIVE52_BENCH
                /* Deterministic small nonzero commands. First sample matches
                 * the zero preview. Keep the actual 20 ms interrupt schedule. */
                position_counts=0;
                CURRENT_RECORD.y_position=step ? mr_public_y[step%24U][0]/8 : 0;
                CURRENT_RECORD.y_angle=step ? mr_public_y[step%24U][1]/8 : 0;
#endif
#if THREE_BOARD_IP570_DRIVE
                /* End the release test at the configured work-zone boundary. */
                if (CURRENT_RECORD.y_position>13107 || CURRENT_RECORD.y_position< -13107) {
                    stop(MR_TRAVEL_ERROR); return;
                }
#if MR_STATIONARY_TAKEOVER
                if (capture_check && !first_sample_still(CURRENT_RECORD.y_position,CURRENT_RECORD.y_angle)) { return; }
#endif
                save_adc_window();
                {
                    /* Position remains a feedback input throughout LQR balancing. */
                    int32_t angle=CURRENT_RECORD.y_angle;
                    if (angle>MR_DRIVE_ANGLE_LIMIT_Q16 || angle< -MR_DRIVE_ANGLE_LIMIT_Q16) { stop(MR_CAPTURE_ERROR); return; }
                    if (step==0U) {
                        if (angle>MR_DRIVE_CAPTURE_ANGLE_Q16 || angle< -MR_DRIVE_CAPTURE_ANGLE_Q16) {
                            stop(MR_CAPTURE_ERROR); return;
                        }
                    }
                }
#endif
#if MR_INPUT_PUBLIC
                CURRENT_RECORD.y_position=mr_public_y[step % MR_RECORD_STEPS][0];
                CURRENT_RECORD.y_angle=mr_public_y[step % MR_RECORD_STEPS][1];
#endif
                publish(MR_ADC,MR_SEND_Y);
            }
        }
#endif
    } else if (g_mr.state==MR_SEND_Y && !spi_active &&
               (!have_cs || elapsed(last_cs)>=100U)) {
        (void)begin_spi(MR_MEAS,MR_SEND_Y,MR_WAIT_RESULT);
    } else if (g_mr.state==MR_WAIT_RESULT) {
        if (spi_done) {
#if LIVE52_SHARED_RETRY
            spi_done=0;
            if (MrFrameType(tx)!=MR_REPLAY) {
                CURRENT_RECORD.y_sent=last_cs;
                replay_reason=have_candidate=0;
            }
#else
            spi_done=0; CURRENT_RECORD.y_sent=last_cs;
#endif
            result_ready.tracking=0;
        }
        if (!spi_active && elapsed(last_cs)>=100U &&
            MrReadyHigh(&result_ready,now_us(),g_mr.ready_edges,GPIOA->IDR&(1U<<14))) {
#if LIVE52_GUARD
            read_stage=READ_INITIAL;
#endif
            (void)begin_spi(MR_READ,MR_WAIT_RESULT,MR_READ_RESULT);
        }
#if LIVE52_GUARD
#if LIVE52_SHARED_RETRY
    } else if (g_mr.state==MR_READ_RESULT && read_stage==SEND_REPLAY) {
        if (elapsed(last_cs)>=100U) {
            (void)begin_spi(MR_REPLAY,MR_READ_RESULT,MR_WAIT_RESULT);
        }
#endif
    } else if (g_mr.state==MR_READ_RESULT && read_stage==WAIT_CONFIRM) {
        if (MrReadyHigh(&result_ready,now_us(),g_mr.ready_edges,GPIOA->IDR&(1U<<14)) &&
            elapsed(last_cs)>=100U) {
            (void)begin_spi(MR_CONFIRM,MR_READ_RESULT,MR_READ_RESULT);
        }
#endif
    } else if (g_mr.state==MR_READ_RESULT && spi_done) {
        spi_done=0;
#if LIVE52_RETRY
        /* Respond only to a valid, early request for this exact sample.
         * No ADC restart, step advance, state update or timer reprogramming. */
        if (rx[MR_SHORT_TYPE]==MR_RESEND_MEAS && step && resent_row!=step+1U &&
#if LIVE52_GUARD
            read_stage==READ_INITIAL &&
#endif
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
            elapsed(CURRENT_RECORD.sample_tick)<8000U &&
#else
            elapsed(CURRENT_RECORD.sample_tick)<2000U &&
#endif
            MrValid(rx,MR_RESEND_MEAS,g_mr.session,step)) {
            resent_row=step+1U;
            ++resend_count;
            publish(MR_READ_RESULT,MR_SEND_Y);
            return;
        }
#endif
#if LIVE52_SHARED_RETRY
        {
            int accepted=accept_command();
            if (!accepted) { return; }
            if (accepted<0) { ++g_mr.frame_errors; stop(MR_FRAME_ERROR); return; }
        }
        read_stage=READ_INITIAL;
        u=candidate;
#else
#if LIVE52_GUARD
        if (!MrValid(rx,read_stage==FETCH_CONFIRM?MR_CONFIRM:MR_RESULT,g_mr.session,step) ||
            (read_stage==FETCH_CONFIRM && (int64_t)MrGet64(rx+MR_DATA_OFFSET)!=candidate)) {
#else
        if (!MrValid(rx,MR_RESULT,g_mr.session,step)) {
#endif
            ++g_mr.frame_errors; stop(MR_FRAME_ERROR);
        } else {
            u=(int64_t)MrGet64(rx+MR_DATA_OFFSET);
            if (u< -MR_U_LIMIT_Q32 || u>MR_U_LIMIT_Q32) { stop(MR_RANGE_ERROR); }
#if MR_INPUT_PUBLIC && !MR_LONG_RUN
            else if (u!=mr_public_expected[step]) { stop(MR_SEQUENCE_ERROR); }
#elif !MR_INPUT_PUBLIC && !THREE_BOARD_IP570_SHADOW
            else if (u!=0) { stop(MR_SEQUENCE_ERROR); }
#endif
            else {
#if LIVE52_GUARD
                if (read_stage==READ_INITIAL) {
                    candidate=u;
                    result_ready.tracking=0;
                    read_stage=WAIT_CONFIRM;
                    return; /* Keep the 9 ms watchdog armed until grant validation. */
                }
                read_stage=READ_INITIAL;
#endif
#endif
                CURRENT_RECORD.requested_u_q32=u;
                CURRENT_RECORD.result_done=last_cs;
#if THREE_BOARD_IP570_VENDOR_MATCH == 6
                {
                    motion_ff_mv=MrMotionFeedforwardUpdate(&motion_ff,-position_counts,
                                                          step,u,CURRENT_RECORD.supply_mv);
                    u+=(int64_t)motion_ff_mv*INT64_C(4294967296)/1000;
                }
#endif
#if MR_LOW_SPEED_COMP
                u+=(int64_t)MrLowSpeedTrim(&low_speed,CURRENT_RECORD.y_position,
                                          CURRENT_RECORD.y_angle,u)*MR_TRIM_Q32_SCALE;
#endif
#if THREE_BOARD_IP570_DRIVE
                timing.read_valid=1;
#endif
#if IP570_EXPERIMENT_B
                u=b_plan(u,CURRENT_RECORD.y_position,CURRENT_RECORD.y_angle);
#endif
                key=__get_PRIMASK(); __disable_irq();
                if (g_mr.state==MR_READ_RESULT) {
#if THREE_BOARD_IP570_DRIVE
                    unsigned checked;
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
                    checked=elapsed(CURRENT_RECORD.sample_tick);
                    if (wl_missed_step || checked>=MR_COMMAND_DEADLINE_US) {
                        if (!wl_missed_step) {
                            ++wl_consec_miss; ++wl_total_misses;
                            if (wl_consec_miss > wl_max_consec_miss) { wl_max_consec_miss = wl_consec_miss; }
                            if (wl_consec_miss >= MR_WIRELESS_MAX_CONSEC_MISS) {
                                stop(MR_COMMAND_TIMEOUT);
                                __set_PRIMASK(key);
                                return;
                            }
                            wl_missed_step = 1;
                            pending_pwm = 0;
                        }
                        if (checked > wl_max_late_us) { wl_max_late_us = checked; }
                        if ((uint16_t)(CURRENT_RECORD.result_done - CURRENT_RECORD.sample_tick) < MR_COMMAND_DEADLINE_US) {
                            CURRENT_RECORD.result_done = (uint16_t)(CURRENT_RECORD.sample_tick + MR_COMMAND_DEADLINE_US);
                        }
                        if (boundary_done || wl_boundary_armed) {
                            g_mr.state = MR_WAIT_BOUNDARY;
                        } else if (elapsed(CURRENT_RECORD.sample_tick) < MR_APPLY_US - 20U) {
                            g_mr.state = MR_WAIT_APPLY;
                            TIM2->CCR1 = (uint16_t)(CURRENT_RECORD.sample_tick + MR_APPLY_US);
                            TIM2->SR = 0xfffdU;
                        } else {
                            while (elapsed(CURRENT_RECORD.sample_tick) < MR_APPLY_US) {}
                            if (elapsed(CURRENT_RECORD.sample_tick) > MR_BOUNDARY_LATEST_US) {
                                stop(MR_APPLY_TIMEOUT);
                                __set_PRIMASK(key);
                                return;
                            }
                            TIM2->CCR1 = (uint16_t)(CURRENT_RECORD.sample_tick + MR_WIRELESS_DRAIN_US);
                            TIM2->SR = 0xfffdU;
                            TIM3->CCER &= ~(1U<<12);
                            GPIOB->CRL = (GPIOB->CRL & ~0xf0U) | 0x20U;
                            GPIOB->BRR = 1U<<1;
                            motor_zero();
                            wl_boundary_armed = 1;
                            TIM3->SR = 0xfffeU; TIM3->DIER = 1;
                            g_mr.state = MR_WAIT_BOUNDARY;
                        }
                    } else {
                        wl_consec_miss = 0;
                        if (!IP570_SCHEDULE_REPLAY) { pending_pwm=MrDrivePwm(u,CURRENT_RECORD.supply_mv); }
                        g_mr.state=MR_WAIT_APPLY;
                        TIM2->CCR1=(uint16_t)(CURRENT_RECORD.sample_tick+MR_APPLY_US);
                        TIM2->SR=0xfffdU;
                        if (checked>max_checked_us) { max_checked_us=checked; checked_row=step+1U; }
                    }
#else
                    if (!IP570_SCHEDULE_REPLAY) { pending_pwm=MrDrivePwm(u,CURRENT_RECORD.supply_mv); }
                    checked=elapsed(CURRENT_RECORD.sample_tick);
                    if (checked>=MR_COMMAND_DEADLINE_US) {
                        stop(MR_COMMAND_TIMEOUT);
                    } else {
                        g_mr.state=MR_WAIT_APPLY;
                        TIM2->CCR1=(uint16_t)(CURRENT_RECORD.sample_tick+MR_APPLY_US);
                        TIM2->SR=0xfffdU;
                        if (checked>max_checked_us) { max_checked_us=checked; checked_row=step+1U; }
                    }
#endif
#else
                    g_mr.state=MR_WAIT_BOUNDARY;
                    TIM3->SR=0xfffeU; TIM3->DIER=1;
#endif
                }
                __set_PRIMASK(key);
#if !LIVE52_SHARED_RETRY
            }
        }
#endif
    } else if (g_mr.state==MR_WAIT_BOUNDARY && boundary_done) {
        publish(MR_WAIT_BOUNDARY,MR_SEND_ACK);
    } else if (g_mr.state==MR_SEND_ACK) {
        if (spi_done) {
            spi_done=0;
            key=__get_PRIMASK(); __disable_irq();
            if (g_mr.state==MR_SEND_ACK) {
#if MR_LONG_RUN
                unsigned ack=(uint16_t)(last_cs-CURRENT_RECORD.sample_tick);
                unsigned boundary=(uint16_t)(CURRENT_RECORD.boundary_tick-CURRENT_RECORD.sample_tick);
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
                if (ack >= (wl_missed_step ? MR_WIRELESS_DRAIN_US : MR_ACK_DEADLINE_US)) {
                    stop(MR_APPLY_TIMEOUT);
                    __set_PRIMASK(key);
                    return;
                }
                if (!wl_missed_step && ack > g_mr.max_ack_us) { g_mr.max_ack_us = ack; }
                if (boundary > g_mr.max_boundary_us) { g_mr.max_boundary_us = boundary; }
#else
                if (ack>=MR_ACK_DEADLINE_US) {
#if THREE_BOARD_IP570_DRIVE
                    stop(MR_APPLY_TIMEOUT);
#else
                    stop(MR_DEADLINE);
#endif
                    __set_PRIMASK(key);
                    return;
                }
                if (ack>g_mr.max_ack_us) { g_mr.max_ack_us=ack; }
                if (boundary>g_mr.max_boundary_us) { g_mr.max_boundary_us=boundary; }
#endif
#endif
#if IP570_EXPERIMENT_B
                b_applied(&CURRENT_RECORD);
#endif
                TIM2->DIER &= ~2U;
                ++step; g_mr.count=step;
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
                wl_missed_step = 0; wl_boundary_armed = 0; wl_step_stashed = 0;
                if (step < MR_MAX_STEPS && wl_stash_len > 0U) {
                    WlStashSlot sl = wl_stash[wl_stash_head];
                    uint16_t s_tick = sl.sample_tick;
                    uint16_t s_enc  = sl.encoder;
                    unsigned s_age  = (uint16_t)(now_us() - s_tick);
                    unsigned pre_missed = (s_age >= MR_COMMAND_DEADLINE_US - 500U) ? 1U : 0U;
                    wl_stash_head = (uint8_t)((wl_stash_head + 1U) & 1U);
                    --wl_stash_len;
                    if (s_age >= 36000U) {
                        stop(MR_OVERRUN);
                    } else if (pre_missed && (wl_consec_miss + 1U) >= MR_WIRELESS_MAX_CONSEC_MISS) {
                        ++wl_consec_miss; ++wl_total_misses;
                        if (wl_consec_miss > wl_max_consec_miss) { wl_max_consec_miss = wl_consec_miss; }
                        stop(MR_COMMAND_TIMEOUT);
                    } else if (!(GPIOA->IDR & (1U<<5)) && key_released) {
                        stop(MR_LOCAL_STOP);
                    } else if (!sl.adc_ok) {
                        adc_fail(10U);
                    } else {
                        unsigned si;
                        unsigned interval = (uint16_t)(s_tick - g_mr.records[(step - 1U) % MR_RECORD_STEPS].sample_tick);
                        if (interval < g_mr.min_interval_us) { g_mr.min_interval_us = interval; }
                        if (interval > g_mr.max_interval_us) { g_mr.max_interval_us = interval; }
                        if (step >= MR_RECORD_STEPS) { ++g_mr.overwritten_rows; }
                        g_mr.active_step = step;
                        wl_step_stashed = 1;
                        CURRENT_RECORD.ready_tick = CURRENT_RECORD.y_sent = CURRENT_RECORD.result_done = CURRENT_RECORD.boundary_tick = 0;
                        CURRENT_RECORD.requested_u_q32 = 0; CURRENT_RECORD.applied_pwm = 0;
                        CURRENT_RECORD.supply_mv = sl.supply_mv; CURRENT_RECORD.fault = 0;
                        CURRENT_RECORD.step = step; CURRENT_RECORD.sample_tick = s_tick; CURRENT_RECORD.encoder = s_enc;
                        for (si = 0U; si < MR_ADC_WINDOW; ++si) { adc_samples[si] = sl.samples[si]; }
                        angle_age_us = sl.angle_age_us;
                        angle_spread = sl.angle_spread;
                        adc_done = 1; boundary_done = 0;
                        CURRENT_RECORD.adc_done = now_us();
                        TIM2->SR = 0xfffdU;
                        if (pre_missed) {
                            ++wl_consec_miss; ++wl_total_misses;
                            if (wl_consec_miss > wl_max_consec_miss) { wl_max_consec_miss = wl_consec_miss; }
                            wl_missed_step = 1; pending_pwm = 0;
                            motor_zero();
                            if (s_age < MR_APPLY_US - 250U) {
                                TIM2->CCR1 = (uint16_t)(s_tick + MR_APPLY_US);
                            } else {
                                CURRENT_RECORD.applied_pwm = 0;
                                CURRENT_RECORD.boundary_tick = (uint16_t)(s_tick + MR_APPLY_US);
                                boundary_done = 1;
                                TIM2->CCR1 = (uint16_t)(s_tick + MR_WIRELESS_DRAIN_US);
                            }
                        } else {
                            TIM2->CCR1 = (uint16_t)(s_tick + MR_COMMAND_DEADLINE_US);
                        }
                        TIM2->DIER |= 2U;
                        g_mr.state = MR_ADC;
                    }
                } else {
                    g_mr.state = (step == MR_MAX_STEPS) ? MR_DONE : MR_IDLE;
                }
#else
                g_mr.state=(step==MR_MAX_STEPS)?MR_DONE:MR_IDLE;
#endif
                if (g_mr.state==MR_DONE) {
                    motor_zero();
                    TIM1->DIER=1;
                    EXTI->IMR &= ~(1U<<14);
                }
            }
            __set_PRIMASK(key);
        } else if (!spi_active && elapsed(last_cs)>=100U) {
            (void)begin_spi(THREE_BOARD_IP570_DRIVE && !IP570_SCHEDULE_REPLAY?MR_APPLIED:MR_VIRTUAL_APPLIED,MR_SEND_ACK,MR_SEND_ACK);
        }
    }
}
#endif /* IP570_LOCAL_EXPERIMENT */
