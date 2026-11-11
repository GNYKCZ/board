#ifndef SECURE_CONTROL_TEST_RECORDS_H
#define SECURE_CONTROL_TEST_RECORDS_H
#include "field.h"
#include "three_run_config.h"
#include "runtime_clock.h"
#include <stddef.h>

#define TEST_RECORD_STEPS THREE_RECORD_STEPS
#define TEST_RECORD_HEADER_BYTES (THREE_BOARD_LONG_RUN ? 192U : 128U)
#define TEST_RECORD_BYTES (16U + 5U*FIELD_BYTES)
#define TEST_RECORD_IMAGE_BYTES (TEST_RECORD_HEADER_BYTES + TEST_RECORD_STEPS * TEST_RECORD_BYTES)
enum { TEST_NOT_RUN, TEST_RUNNING, TEST_COMPLETE, TEST_PASS, TEST_FAIL };
typedef struct { uint8_t bytes[TEST_RECORD_IMAGE_BYTES]; } TestRecords;
/* Public 25 ms KAT only. Single main-loop writer, freeze before SWD extraction.
 * Long-run P25519 schema 4 keeps 24 rows, progress at 108/112/116, metrics at 126,
 * peak control-round contexts at 158, and header CRC at 190.
 * PASS indicates complete committed local records; flags=3 additionally means online golden match.
 * flags=5 uses offline two-share reconstruction and must not claim onboard golden verification.
 * Commit/version checks are supplied by the test runner, not inferred from values. */
extern TestRecords g_test_records;
int test_records_begin(TestRecords *records, unsigned role, const uint8_t run_id[16]);
int test_records_append(TestRecords *records, uint64_t step, const FieldElement own[5],
                         const FieldElement peer[5], int committed);
/* flags=5: committed local record; no online reconstruction claim. */
int test_records_append_local(TestRecords *records,uint64_t step,const FieldElement own[5],int committed);
int test_records_finish(TestRecords *records);
void test_records_fail(TestRecords *records, uint32_t reason);
unsigned test_records_status(const TestRecords *records);
enum PeerMetric { PEER_METRIC_IRQ_POLL, PEER_METRIC_PREFIX_CPU, PEER_METRIC_MEASUREMENT,
    PEER_METRIC_RECORD, PEER_METRIC_COMMAND, PEER_METRIC_SEED_SLICE,
    PEER_METRIC_PREFIX_PREPARATION, PEER_METRIC_PREFIX_TRANSFER };
void test_records_metric_max(TestRecords *records, unsigned metric, uint32_t cycles, uint32_t control_round);
void test_records_seal(TestRecords *records);
#endif
