#include "dealer.h"
#include <string.h>
enum { IDLE, RUNNING, READY, FAILED };
static void wipe(void *data,size_t length)
{ volatile uint8_t *p=(volatile uint8_t *)data; while (length--!=0U) { *p++=0U; } }
void client_dealer_clear(ClientDealer *job) { if (job) { wipe(job,sizeof(*job)); } }
static int fail(ClientDealer *job) { client_dealer_clear(job); job->phase=FAILED; return -1; }
int client_dealer_begin(ClientDealer *job,const DealerSeed seeds[2],uint64_t step,DealerRandom random,void *context)
{
    if (!job || !seeds || job->phase!=IDLE || !random || !seeds[0].key || !seeds[1].key ||
        memcmp(seeds[0].key,seeds[1].key,32U)==0) { return -1; }
    if (wire_seed_stream_init_id(&job->stream[0],seeds[0].key,step,1U)!=0 ||
        wire_seed_stream_init_id(&job->stream[1],seeds[1].key,step,2U)!=0) { return fail(job); }
    job->random=random; job->random_context=context; job->phase=RUNNING; return 0;
}
static int masks(ClientDealer *job)
{
    uint8_t raw[SC_TRUNC_MASK_BYTES],be[FIELD_BYTES]; FieldElement value,half; unsigned i,j;
    if (job->random(job->random_context,raw,sizeof(raw))!=0) { return fail(job); }
    for (i=0U;i<2U*SC_STATE;++i) {
        unsigned length=(i&1U)?SC_TRUNC_RP_BYTES:SC_TRUNC_R_BYTES;
        unsigned offset=(i/2U)*SC_TRUNC_MASK_STRIDE+((i&1U)?SC_TRUNC_R_BYTES:0U);
        memset(be,0,sizeof(be));
        for (j=0U;j<length;++j) { be[FIELD_BYTES-1U-j]=raw[offset+j]; }
        be[FIELD_BYTES-length]&=(uint8_t)((i&1U)?0xffU:0x1fU);
        if (field_from_bytes_be(&value,be)!=0) { wipe(raw,sizeof(raw)); return fail(job); }
        memset(be,0,sizeof(be)); be[FIELD_BYTES-length]=(uint8_t)((i&1U)?0x80U:0x10U);
        (void)field_from_bytes_be(&half,be);
        (void)field_sub(&value,&value,&half);
        (void)field_sub(&job->correction.masks[i/2U][i&1U],&value,&job->correction.masks[i/2U][i&1U]);
    }
    wipe(raw,sizeof(raw)); wipe(&value,sizeof(value)); wipe(be,sizeof(be));
    job->phase=READY; return 1;
}
int client_dealer_poll(ClientDealer *job)
{
    unsigned at,role,index; FieldElement value; int status;
    if (!job) { return -1; }
    if (job->phase==READY) { return 1; }
    if (job->phase!=RUNNING) { return -1; }
    at=job->position;
    if (at<2U*SC_UV_WORDS) {
        role=at&1U; index=at/2U;
        status=wire_seed_field(&job->stream[role],&value);
        if (status<0) { return fail(job); }
        if (!status) { return 0; }
        if (!role) { job->pair=value; }
        else {
            FieldElement *dest=index<SC_MATRIX_WORDS?&job->u[index]:&job->v[index-SC_MATRIX_WORDS];
            (void)field_add(dest,&job->pair,&value);
        }
    } else if (at<2U*SC_UV_WORDS+SC_ROWS) {
        FieldAccumulator acc; unsigned col,row=at-2U*SC_UV_WORDS;
        status=wire_seed_field(&job->stream[0],&value);
        if (status<0) { return fail(job); }
        if (!status) { return 0; }
        field_acc_init(&acc,NULL);
        for (col=0U;col<SC_INNER;++col) { field_acc_product_canonical(&acc,&job->u[SC_INNER*row+col],&job->v[col]); }
        (void)field_acc_finish(&job->correction.w[row],&acc);
        (void)field_sub(&job->correction.w[row],&job->correction.w[row],&value);
    } else if (at<2U*SC_UV_WORDS+SC_CORRECTION_WORDS) {
        status=wire_seed_field(&job->stream[0],&value);
        if (status<0) { return fail(job); }
        if (!status) { return 0; }
        index=at-2U*SC_UV_WORDS-SC_ROWS; job->correction.masks[index/2U][index&1U]=value;
    } else { return masks(job); }
    ++job->position; return 0;
}
int client_dealer_take(ClientDealer *job,RuntimeCorrection *out)
{
    if (!job || job->phase!=READY || !out) { return -1; }
    *out=job->correction; client_dealer_clear(job); return 0;
}
const RuntimeCorrection *client_dealer_peek(const ClientDealer *job)
{
    return job != NULL && job->phase == READY ? &job->correction : NULL;
}
