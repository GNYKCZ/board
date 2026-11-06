#include "test_records.h"
#include "wire.h"
#include <string.h>

#include "test_records_kat.inc"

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
    memcpy(records->bytes, "P2REC002", 8U);
    records->bytes[9] = 2U;
    records->bytes[10] = (uint8_t)role;
    records->bytes[STATUS_OFFSET] = TEST_RUNNING;
    records->bytes[13] = TEST_RECORD_STEPS;
    put64(records->bytes + 16U, TEST_KAT_FIRST_STEP);
    memcpy(records->bytes + 24U, run_id, 16U);
    memcpy(records->bytes + 40U, test_kat_controller_digest, 32U);
    memcpy(records->bytes + 72U, test_kat_file_digest, 32U);
    checksum(records->bytes, TEST_RECORD_HEADER_BYTES);
    return 0;
}

void test_records_fail(TestRecords *records, uint32_t reason)
{
    if (records == NULL || test_records_status(records) == TEST_NOT_RUN) { return; }
    if (test_records_status(records) != TEST_FAIL) {
        put32(records->bytes + ERROR_OFFSET, reason == 0U ? 1U : reason);
    }
    records->bytes[STATUS_OFFSET] = TEST_FAIL;
    checksum(records->bytes, TEST_RECORD_HEADER_BYTES);
}

int test_records_append(TestRecords *records, uint64_t step, const FieldElement own[5],
                         const FieldElement peer[5], int committed)
{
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
}

int test_records_append_local(TestRecords *records,uint64_t step,const FieldElement own[5],int committed)
{
    unsigned i,count; uint8_t *row;
    if (!records || !own || test_records_status(records)!=TEST_RUNNING) { return -1; }
    count=((unsigned)records->bytes[COUNT_OFFSET]<<8)|records->bytes[COUNT_OFFSET+1U];
    if (!committed || count>=TEST_RECORD_STEPS || step!=TEST_KAT_FIRST_STEP+count) {
        test_records_fail(records,1U); return -1;
    }
    for (i=0;i<5U;++i) { if (!field_is_canonical(&own[i])) { test_records_fail(records,2U); return -1; } }
    row=records->bytes+TEST_RECORD_HEADER_BYTES+count*TEST_RECORD_BYTES;
    put64(row,step);
    for (i=0;i<5U;++i) { (void)field_to_bytes_be(row+8U+i*FIELD_BYTES,&own[i]); }
    put32(row+8U+5U*FIELD_BYTES,5U); checksum(row,TEST_RECORD_BYTES);
    ++count; records->bytes[COUNT_OFFSET]=(uint8_t)(count>>8); records->bytes[COUNT_OFFSET+1U]=(uint8_t)count;
    if (count==TEST_RECORD_STEPS) { records->bytes[STATUS_OFFSET]=TEST_COMPLETE; }
    checksum(records->bytes,TEST_RECORD_HEADER_BYTES); return 0;
}

int test_records_finish(TestRecords *records)
{
    if (records == NULL || test_records_status(records) != TEST_COMPLETE) { return -1; }
    records->bytes[STATUS_OFFSET] = TEST_PASS;
    checksum(records->bytes, TEST_RECORD_HEADER_BYTES);
    return 0;
}
