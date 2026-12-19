/* Deterministic loopback for the public S2 build. No motor or peripherals.
 * The gateway and both peer runtimes run their production state machines.
 * Simulate only the transport adapters and the motor feedback. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "gateway.h"
#include "motor_remote.h"
#include "records.h"
#include "p1_link.h"
#include "drive_correction_seed.h"
#include "three_session_ip570_drive3_m_netdrive_qx26480.inc"
/* Both projects give their own correction struct the same typedef. */
#define RuntimeCorrection PeerCorrection
#include "p2_client.h"
#undef RuntimeCorrection

volatile uint32_t g_gateway_ms;
uint16_t Timebase_Microseconds(void) { return (uint16_t)(g_gateway_ms*1000U); }
void USART1Debug_Poll(void) {}
int GatewayBoard_Init(void) { return 0; }
int MotorTest_Init(uint32_t now) { (void)now; return 0; }
int MotorTest_Poll(uint32_t now) { (void)now; return 0; }
void GatewayUart2_Stop(void) {}

static RoundRuntime peer[2];
static MaterialPool pool;
static P2Client client;
static uint8_t frame[2][WIRE_MAX_TX_BYTES];
static size_t length[2];
static uint8_t p1_result[CLIENT_UART_RESULT_BYTES];
static const uint64_t epoch=UINT64_C(0x1200000001);
static const GatewayLinkRequest *request[2];
static unsigned generated, urgent, permit, corrected, corrupt, delay, invalid_word;
static int32_t reference[SC_STATE];
static uint16_t noise[THREE_RUN_STEPS][SC_STATE];

static int masks(void *ctx,uint8_t *out,size_t n)
{
    WireSeedStream stream;
    unsigned i;
    (void)ctx;
    assert(n==SC_TRUNC_MASK_BYTES && generated<THREE_RUN_STEPS);
    assert(!wire_seed_stream_init_id(&stream,three_mask_key,three_first+generated,4));
    assert(!wire_seed_read(&stream,out,n));
    for (i=0;i<SC_STATE;i++) {
        const uint8_t *p=out+i*SC_TRUNC_MASK_STRIDE+SC_TRUNC_R_BYTES;
        noise[generated][i]=(uint16_t)(p[0]+256U*p[1]);
    }
    generated++;
    return 0;
}

static int64_t oracle(unsigned row,const int32_t *y)
{
    int32_t next[SC_STATE];
    int64_t sum=0;
    unsigned i,j;
    for (i=0;i<SC_ROWS;i++) {
        sum=0;
        for (j=0;j<SC_INNER;j++) {
            sum+=(int64_t)three_matrix[i][j]*(j<SC_STATE?reference[j]:y[j-SC_STATE]);
        }
        if (i<SC_STATE) {
            int64_t rounded=sum+noise[row][i];
            next[i]=(int32_t)(rounded/65536-(rounded%65536<0));
        }
    }
    memcpy(reference,next,sizeof(next));
    return sum;
}

static void exchange(unsigned tag)
{
    unsigned i;
    for (i=0;i<2;i++) { assert(!runtime_sent(&peer[i],tag,peer[i].step)); }
    for (i=0;i<2;i++) { assert(!runtime_peer(&peer[i],frame[1-i],length[1-i])); }
}

static void prefix(uint64_t step)
{
    FieldElement words[2][SC_P1_WORDS],cache[2][SC_MATRIX_WORDS];
    unsigned i,j;
    for (i=0;i<2;i++) {
        WireSeedStream stream;
        assert(!wire_seed_stream_init_id(&stream,three_keys[i],step,i+1));
        for (j=0;j<(i?SC_UV_WORDS:SC_P1_WORDS);j++) {
            int rc;
            do { rc=wire_seed_field(&stream,&words[i][j]); } while (!rc);
            assert(rc==1);
            if (j<SC_MATRIX_WORDS) {
                assert(!field_sub(&cache[i][j],&peer[i].matrix[j],&words[i][j]));
            }
        }
        if (!i) {
            PeerCorrection correction;
            memcpy(correction.w,words[0]+SC_UV_WORDS,sizeof(correction.w));
            memcpy(correction.masks,words[0]+SC_UV_WORDS+SC_ROWS,sizeof(correction.masks));
            assert(!material_stage(&pool,three_binding,step,&correction));
        }
        assert(!runtime_start_cached(&peer[i],step,words[i],words[i]+SC_MATRIX_WORDS,
                                     frame[i],sizeof(frame[i]),&length[i],step==three_first?NULL:cache[i]));
    }
    if (invalid_word) {
        /* A malformed last residue must abort before any share is applied. */
        memset(frame[1]+length[1]-FIELD_BYTES,0xff,FIELD_BYTES);
        assert(!runtime_sent(&peer[0],WIRE_PREFIX,step));
        assert(runtime_peer(&peer[0],frame[1],length[1])<0);
        assert(!runtime_ready_to_start(&peer[0]) && !pool.active);
        return;
    }
    exchange(WIRE_PREFIX);
    assert(!p2_client_prepare_measurement(&client,step));
}

static void send_one(unsigned i,unsigned tag)
{
    assert(!runtime_emit(&peer[i],tag,frame[i],sizeof(frame[i]),&length[i]));
    assert(!runtime_sent(&peer[i],tag,peer[i].step));
    assert(!runtime_peer(&peer[1-i],frame[i],length[i]));
}

static void compute(const GatewayLinkRequest *q)
{
    size_t n;
    assert(!client_uart_check(q->tx,q->tx_length));
    assert(!runtime_input(&peer[0],q->tx,q->tx_length-2,frame[0],sizeof(frame[0]),&length[0]));
    assert(!p2_client_apply_input(&client,frame[1],sizeof(frame[1]),&length[1]));
    exchange(WIRE_SUFFIX);
    send_one(1,WIRE_TRUNCATION);
    send_one(0,WIRE_READY);
    send_one(1,WIRE_READY);
    assert(!runtime_emit(&peer[0],WIRE_OUTPUT,p1_result,sizeof(p1_result),&n));
    assert(n+2==sizeof(p1_result) && !client_uart_seal(p1_result,n+2));
    assert(!runtime_sent(&peer[0],WIRE_OUTPUT,q->step));
    assert(!p2_client_publish(&client));
}

static void correct(const GatewayLinkRequest *q)
{
    FieldElement shares[2][SC_STATE];
    unsigned i,j;
    assert(!client_drive_masks(shares[0],drive_correction_seed,epoch,q->step));
    assert(!client_drive_share_decode(q->tx,q->step,epoch,shares[1]));
    for (i=0;i<2;i++) {
        for (j=0;j<SC_STATE;j++) {
            assert(!field_add(&peer[i].state[j],&peer[i].state[j],&shares[i][j]));
        }
    }
    for (j=0;j<SC_STATE;j++) {
        FieldElement x;
        int64_t value;
        assert(!field_add(&x,&peer[0].state[j],&peer[1].state[j]));
        assert(!field_to_i64(&value,&x) && value==reference[j]);
    }
    prefix(q->step);
    corrected=1;
}

static void complete(unsigned i,const uint8_t *data,size_t n)
{
    assert(!Gateway_LinkComplete(i,request[i]->token,data,n,1,g_gateway_ms));
    request[i]=NULL;
}

static int poll(void *ctx,uint32_t now)
{
    const GatewayLinkRequest *q;
    unsigned i;
    (void)ctx; (void)now;
    for (i=0;i<2;i++) {
        if (!request[i]) { request[i]=Gateway_NextRequest(i); }
        if (request[i] && request[i]->kind==GW_IO_BIND) { complete(i,three_binding,32); }
    }
    if ((q=request[1])!=NULL) {
        if (!urgent) { urgent=1; return GW_LINK_URGENT; }
        urgent=0;
        if (q->rx_length) {
            size_t n;
            const uint8_t *data=p2_client_read_begin(&client,&n);
            assert(data && n==q->rx_length);
            for (i=0;i<n;i++) { assert(!q->tx[i]); }
            complete(1,data,n);
            assert(p2_client_read_end(&client,n,1)==(q->kind==GW_IO_RESULT));
        } else {
            if (q->kind==GW_IO_DRIVE_CORRECTION) { correct(q); }
            else {
                int rc=p2_client_receive(&client,q->tx,q->tx_length);
                assert(rc==(q->kind==GW_IO_PERMIT));
                if (rc) { permit=1; }
            }
            complete(1,NULL,0);
        }
    }
    if ((q=request[0])!=NULL) {
        if (q->kind==GW_IO_INPUT && permit) {
            compute(q);
            permit=0;
            delay=(unsigned)(q->step&1U)*3U;
            if (corrupt) { p1_result[9]^=1U; }
        }
        if (q->kind==GW_IO_INPUT && client.base+client.result_pending>q->step) {
            if (delay) { --delay; }
            else { complete(0,p1_result,sizeof(p1_result)); }
        } else if (q->kind==GW_IO_DRIVE_CORRECTION && corrected) {
            uint8_t ack[CLIENT_DRIVE_CORRECTION_ACK_BYTES];
            assert(!client_drive_ack_encode(ack,q->step,epoch));
            complete(0,ack,sizeof(ack));
            corrected=0;
        }
    }
    return 1;
}

static void stop(void *ctx) { (void)ctx; request[0]=request[1]=NULL; }
static void wait_for(enum GatewayFlow expected)
{
    unsigned limit=1000;
    while (Gateway_State()!=expected && limit--) {
        assert(Gateway_State()!=GW_FLOW_FAULT);
        Gateway_Poll();
    }
    assert(Gateway_State()==expected);
}

int main(int argc,char **argv)
{
    GatewayLinkDriver driver={poll,stop,NULL};
    GatewaySessionConfig cfg={0};
    unsigned row,i,j;
    int mismatch=argc>1 && !strcmp(argv[1],"epoch");
    corrupt=argc>1 && !strcmp(argv[1],"crc");
    assert(!field_self_test() && !wire_self_test());
    assert(MrCrc((const uint8_t *)"123456789",9)==0xcbf43926U);
    Gateway_Init();
    cfg.run=three_run; cfg.identity=three_identity; cfg.epoch=three_epoch;
    cfg.first_step=three_first; cfg.steps=THREE_RUN_STEPS;
    cfg.round_budget_ms=20; cfg.maintenance_budget_ms=cfg.startup_budget_ms=30000;
    cfg.output_limit_q32=MR_U_LIMIT_Q32; cfg.random=masks;
    memcpy(cfg.dealer_keys,three_keys,sizeof(three_keys));
    memcpy(cfg.measurement_key,three_measurement_key,32);
    assert(!Gateway_LoadSession(&cfg,&driver,0));
    for (i=0;i<2;i++) {
        FieldElement x[SC_PREFIX_WORDS];
        const uint8_t *bytes;
        {
#define BOARD_ROLE_P1 1
#include "../Platform/peer_profile_ip570_drive3_m_netdrive_qx26480.inc"
#undef BOARD_ROLE_P1
            bytes=peer_initial_bytes;
        }
        if (i) {
#define BOARD_ROLE_P1 0
#include "../Platform/peer_profile_ip570_drive3_m_netdrive_qx26480.inc"
#undef BOARD_ROLE_P1
            bytes=peer_initial_bytes;
        }
        for (j=0;j<SC_PREFIX_WORDS;j++) { assert(!field_from_bytes_be(x+j,bytes+32*j)); }
        assert(!runtime_init(&peer[i],i?WIRE_P2:WIRE_P1,three_first,x,x+SC_MATRIX_WORDS,
                             i?NULL:&pool,i?NULL:three_binding));
    }
    assert(!p2_client_init_compact(&client,&peer[1],three_binding,three_measurement_key));
    invalid_word=argc>1 && !strcmp(argv[1],"invalid-word");
    prefix(three_first);
    if (invalid_word) { return 0; }
    for (row=0;row<THREE_RUN_STEPS;row++) {
        const int32_t *y=three_y[row%24];
        int32_t d=(int32_t)(row%7)-3,delta[4];
        int64_t output;
        uint64_t step;
        wait_for(GW_FLOW_READY);
        g_gateway_ms=row*20U;
        assert(!Gateway_SubmitMeasurement(three_first+row,y,g_gateway_ms,g_gateway_ms));
        if (argc>1 && !strcmp(argv[1],"deadline")) {
            g_gateway_ms+=cfg.round_budget_ms;
            wait_for(GW_FLOW_FAULT);
            assert(g_gateway_business_records.first_error==GW_BUS_TIMEOUT);
            return 0;
        }
        if (corrupt) { wait_for(GW_FLOW_FAULT); assert(g_gateway_business_records.first_error==GW_BUS_RESULT); return 0; }
        wait_for(GW_FLOW_APPLY);
        assert(Gateway_TakeOutput(&step,&output,g_gateway_ms)==1 && step==three_first+row);
        assert(output==oracle(row,y));
        if (row%5!=4) { assert(!Gateway_PrepareDriveMasks(step,epoch,g_gateway_ms)); }
        /* Vary the simulated gap to interrupt refill at different fragments. */
        for (i=0;i<(row%7U?96U:1U);i++) { Gateway_Poll(); }
        g_gateway_ms+=10;
        if (mismatch) {
            assert(Gateway_ConfirmDriveApplied(step,epoch+1,d,d,g_gateway_ms)<0);
            assert(Gateway_State()==GW_FLOW_FAULT && g_gateway_business_records.first_error==GW_BUS_SEQUENCE);
            return 0;
        }
        client_drive_state_correction(d,d,delta);
        for (j=0;j<SC_STATE;j++) { reference[j]+=delta[j]; }
        assert(!Gateway_ConfirmDriveApplied(step,epoch,d,d,g_gateway_ms));
    }
    assert(Gateway_State()==GW_FLOW_DONE && generated==THREE_RUN_STEPS);
    assert(g_gateway_business_records.fragments_sent==4U*THREE_RUN_STEPS);
    printf("PASS %u outputs, %u corrections, %u fragments\n",row,row-1,4*row);
    return 0;
}
