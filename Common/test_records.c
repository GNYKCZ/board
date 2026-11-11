/* Last modified: 2026-11-07 12:57:19 UTC+8. */
#include "test_records.h"
#include "wire.h"
#include <string.h>

#if THREE_BOARD_IP570_DRIVE
#include "test_records_ip570_drive_kat.inc"
#elif THREE_BOARD_IP570_SHADOW
#include "test_records_ip570_shadow_kat.inc"
#elif THREE_BOARD_IP570
#include "test_records_ip570_kat.inc"
#elif THREE_BOARD_LONG_RUN
#include "test_records_long_kat.inc"
#else
#include "test_records_kat.inc"
#endif

TestRecords g_test_records;
enum { STATUS_OFFSET = 11, COUNT_OFFSET = 14, ERROR_OFFSET = 104 };

static void put32(uint8_t *out, uint32_t value)
{
    unsigned i;
    for (i = 4U; i != 0U; --i) { out[i - 1U] = (uint8_t)value; value >>= 8; }
}

static void put64(uint8_t *out, uint64_t value)
{
    unsigned i;
    for (i = 8U; i != 0U; --i) { out[i - 1U] = (uint8_t)value; value >>= 8; }
}

static void checksum(uint8_t *out, size_t length)
{
    uint16_t crc = wire_crc16_ccitt_false(out, length - 2U);
    out[length - 2U] = (uint8_t)(crc >> 8);
    out[length - 1U] = (uint8_t)crc;
}

unsigned test_records_status(const TestRecords *records)
{
    return records == NULL ? TEST_NOT_RUN : records->bytes[STATUS_OFFSET];
}

int test_records_begin(TestRecords *records, unsigned role, const uint8_t run_id[16])
{
    if (records == NULL || run_id == NULL || (role != 1U && role != 2U)) { return -1; }
    memset(records, 0, sizeof(*records));
    memcpy(records->bytes, THREE_BOARD_LONG_RUN ? "P2REC004" : "P2REC002", 8U);
    records->bytes[9] = THREE_BOARD_LONG_RUN ? 4U : 2U;
    records->bytes[10] = (uint8_t)role;
    records->bytes[STATUS_OFFSET] = TEST_RUNNING;
    records->bytes[13] = TEST_RECORD_STEPS;
    put64(records->bytes + 16U, TEST_KAT_FIRST_STEP);
    memcpy(records->bytes + 24U, run_id, 16U);
    memcpy(records->bytes + 40U, test_kat_controller_digest, 32U);
    memcpy(records->bytes + 72U, test_kat_file_digest, 32U);
#if THREE_BOARD_LONG_RUN
    put32(records->bytes + 116U, THREE_RUN_STEPS);
#endif
    checksum(records->bytes, TEST_RECORD_HEADER_BYTES);
    return 0;
}

void test_records_fail(TestRecords *records, uint32_t reason)
{
    if (records == NULL || test_records_status(records) == TEST_NOT_RUN ||
        test_records_status(records) == TEST_PASS || test_records_status(records) == TEST_FAIL) { return; }
    if (test_records_status(records) != TEST_FAIL) {
        put32(records->bytes + ERROR_OFFSET, reason == 0U ? 1U : reason);
    }
    records->bytes[STATUS_OFFSET] = TEST_FAIL;
    checksum(records->bytes, TEST_RECORD_HEADER_BYTES);
}

int test_records_append(TestRecords *records, uint64_t step, const FieldElement own[5],
                         const FieldElement peer[5], int committed)
{
#if THREE_BOARD_LONG_RUN
    unsigned i;
    if (own == NULL || peer == NULL) { return -1; }
    if (step >= TEST_KAT_WINDOW_FIRST && step < TEST_KAT_FIRST_STEP + THREE_RUN_STEPS) {
        for (i = 0U; i < 5U; ++i) {
            FieldElement sum;
            uint8_t bytes[FIELD_BYTES];
            if (field_add(&sum, &own[i], &peer[i]) != FIELD_OK ||
                field_to_bytes_be(bytes, &sum) != FIELD_OK ||
                memcmp(bytes, test_kat_expected[(unsigned)(step - TEST_KAT_WINDOW_FIRST)] + i * FIELD_BYTES,
                       FIELD_BYTES) != 0) { test_records_fail(records, 3U); return -1; }
        }
    }
    return test_records_append_local(records, step, own, committed);
#else
    uint8_t *row;
    unsigned i, count;
    int matched = committed != 0;
    if (records == NULL || test_records_status(records) != TEST_RUNNING) { return -1; }
    count = ((unsigned)records->bytes[COUNT_OFFSET] << 8) | records->bytes[COUNT_OFFSET + 1U];
    if (own == NULL || peer == NULL || count >= TEST_RECORD_STEPS || step != TEST_KAT_FIRST_STEP + count) {
        test_records_fail(records, 1U); return -1;
    }
    for (i = 0U; i < 5U; ++i) {
        if (!field_is_canonical(&own[i]) || !field_is_canonical(&peer[i])) {
            test_records_fail(records, 2U); return -1;
        }
    }
    row = records->bytes + TEST_RECORD_HEADER_BYTES + count * TEST_RECORD_BYTES;
    put64(row, step);
    for (i = 0U; i < 5U; ++i) {
        FieldElement sum;
        uint8_t bytes[FIELD_BYTES];
        (void)field_to_bytes_be(row + 8U + i * FIELD_BYTES, &own[i]);
        (void)field_add(&sum, &own[i], &peer[i]);
        (void)field_to_bytes_be(bytes, &sum);
        if (memcmp(bytes, test_kat_expected[count] + i * FIELD_BYTES, FIELD_BYTES) != 0) { matched = 0; }
    }
    put32(row + 8U+5U*FIELD_BYTES, (committed ? 1U : 0U) | (matched ? 2U : 0U));
    checksum(row, TEST_RECORD_BYTES);
    ++count;
    records->bytes[COUNT_OFFSET] = (uint8_t)(count >> 8);
    records->bytes[COUNT_OFFSET + 1U] = (uint8_t)count;
    if (!matched) { test_records_fail(records, 3U); return -1; }
    if (count == TEST_RECORD_STEPS) { records->bytes[STATUS_OFFSET] = TEST_COMPLETE; }
    checksum(records->bytes, TEST_RECORD_HEADER_BYTES);
    return 0;
#endif
}

int test_records_append_local(TestRecords *records,uint64_t step,const FieldElement own[5],int committed)
{
    unsigned i,count,total; uint8_t *row;
    if (!records || !own || test_records_status(records)!=TEST_RUNNING) { return -1; }
    count=((unsigned)records->bytes[COUNT_OFFSET]<<8)|records->bytes[COUNT_OFFSET+1U];
    total=count;
#if THREE_BOARD_LONG_RUN
    total=0U;
    for (i=108U;i<112U;++i) { total=(total<<8)|records->bytes[i]; }
#endif
    if (!committed || total>=THREE_RUN_STEPS || step!=TEST_KAT_FIRST_STEP+total) {
        test_records_fail(records,1U); return -1;
    }
    for (i=0;i<5U;++i) { if (!field_is_canonical(&own[i])) { test_records_fail(records,2U); return -1; } }
    row=records->bytes+TEST_RECORD_HEADER_BYTES+(total%TEST_RECORD_STEPS)*TEST_RECORD_BYTES;
    memset(row,0,TEST_RECORD_BYTES);
    put64(row,step);
    for (i=0;i<5U;++i) { (void)field_to_bytes_be(row+8U+i*FIELD_BYTES,&own[i]); }
    put32(row+8U+5U*FIELD_BYTES,5U);
#if !THREE_BOARD_IP570_STATE3
    checksum(row,TEST_RECORD_BYTES);
#endif
    ++total;
    if (count<TEST_RECORD_STEPS) { ++count; }
    records->bytes[COUNT_OFFSET]=(uint8_t)(count>>8); records->bytes[COUNT_OFFSET+1U]=(uint8_t)count;
#if THREE_BOARD_LONG_RUN
    put32(records->bytes+108U,total);
    put32(records->bytes+112U,total%TEST_RECORD_STEPS);
#endif
    if (total==THREE_RUN_STEPS) { records->bytes[STATUS_OFFSET]=TEST_COMPLETE; }
#if !THREE_BOARD_IP570_STATE3
    checksum(records->bytes,TEST_RECORD_HEADER_BYTES);
#endif
    return 0;
}

int test_records_finish(TestRecords *records)
{
    if (records == NULL || test_records_status(records) != TEST_COMPLETE) { return -1; }
    records->bytes[STATUS_OFFSET] = TEST_PASS;
    checksum(records->bytes, TEST_RECORD_HEADER_BYTES);
    return 0;
}
void test_records_metric_max(TestRecords *records, unsigned metric, uint32_t cycles, uint32_t control_round)
{
#if THREE_BOARD_LONG_RUN
    uint32_t value = 0U;
    unsigned i;
    uint8_t *bytes;
    if (records == NULL || metric >= 8U ||
        (test_records_status(records) != TEST_RUNNING && test_records_status(records) != TEST_COMPLETE)) { return; }
    bytes = records->bytes + 126U + metric * 4U;
    for (i = 0U; i < 4U; ++i) { value = (value << 8) | bytes[i]; }
    if (cycles > value) { put32(bytes, cycles); put32(records->bytes + 158U + metric * 4U, control_round); }
#else
    (void)records; (void)metric; (void)cycles; (void)control_round;
#endif
}
void test_records_seal(TestRecords *records)
{
    if (records == NULL) { return; }
#if THREE_BOARD_IP570_STATE3
    /* The ring is frozen by the peer service before export initialization. */
    {
        unsigned i,count=((unsigned)records->bytes[COUNT_OFFSET]<<8)|records->bytes[COUNT_OFFSET+1U];
        for (i=0U;i<count && i<TEST_RECORD_STEPS;++i) {
            checksum(records->bytes+TEST_RECORD_HEADER_BYTES+i*TEST_RECORD_BYTES,TEST_RECORD_BYTES);
        }
    }
#endif
    checksum(records->bytes, TEST_RECORD_HEADER_BYTES);
}
