#include "three_client.h"
#include "client_link.h"
#include "client_uart_frame.h"
#include "three_board_public.h"
#include <string.h>

#include "three_client_fixture.inc"

enum { FAIL_INIT = 1, FAIL_HELLO, FAIL_PRELOAD, FAIL_CREDIT, FAIL_SEND,
       FAIL_P1_RESULT, FAIL_P2_RESULT, FAIL_RECONSTRUCT, FAIL_REFILL };
#define CHUNK_BYTES 52U
#define MAX_ADDRESS_ATTEMPTS 32U
#define MATERIAL_SLOTS 4U
#define LOW_WATERMARK 2U

static enum ClientLinkState wait_lane(enum ClientLinkLane lane, const volatile uint32_t *ticks)
{
    enum ClientLinkState state;
    do {
        client_link_poll(*ticks);
        state = client_link_state(lane);
    } while (state == LINK_ACTIVE);
    return state;
}

static int i2c_exchange(const volatile uint32_t *ticks, volatile ThreeClientRecords *records,
                        uint8_t *read, const uint8_t *write, uint16_t length,
                        uint32_t started, uint32_t budget)
{
    unsigned attempts;
    for (attempts = 0U; attempts < MAX_ADDRESS_ATTEMPTS; ++attempts) {
        uint32_t now = *ticks;
        uint32_t elapsed = now - started;
        enum ClientLinkState state;
        int launched;
        if (elapsed >= budget) { return -1; }
        launched = read != NULL ? client_link_i2c_read(read, length, now, budget - elapsed) :
                                 client_link_i2c_write(write, length, now, budget - elapsed);
        if (launched != 0) { return -1; }
        state = wait_lane(LINK_I2C, ticks);
        if (state == LINK_DONE) { return client_link_release(LINK_I2C); }
        if (state != LINK_ADDRESS_NACK || client_link_release(LINK_I2C) != 0) { return -1; }
        ++records->address_retries;
        now = *ticks;
        while (*ticks == now) {
            client_link_poll(*ticks);
            if (client_link_error() != LINK_NO_ERROR) { return -1; }
        }
    }
    return -1;
}

static int preload(const volatile uint32_t *ticks, volatile ThreeClientRecords *records,
                   const ClientRound *round, unsigned row)
{
    uint8_t frame[WIRE_P2_COMPACT_MAX_BYTES];
    unsigned i;
    uint32_t start = *ticks;
    for (i = 0U; i < 4U; ++i) {
        if (wire_p2_compact_encode(frame, sizeof(frame), round->binding,
                (uint8_t)(WIRE_P2_COMPACT_FRAGMENT + i), THREE_FIRST + row,
                three_correction[row] + i * CHUNK_BYTES, CHUNK_BYTES) != 0 ||
            i2c_exchange(ticks, records, NULL, frame, sizeof(frame), start, THREE_TIMEOUT_MS) != 0) {
            return -1;
        }
    }
    return 0;
}

/* The public feeder fills only consecutive slots and starts no partial group.
 * A snapshot disagreeing with that ledger closes the run. */
static int query_credit(const volatile uint32_t *ticks, volatile ThreeClientRecords *records,
                        const ClientRound *round, uint64_t number, unsigned stock)
{
    uint8_t query[WIRE_P2_COMPACT_OVERHEAD], reply[WIRE_P2_COMPACT_STATUS_BYTES];
    uint64_t base = 0U;
    WireFrame decoded;
    uint32_t start = *ticks;
    unsigned i;
    if (stock > MATERIAL_SLOTS ||
        wire_p2_compact_encode(query, sizeof(query), round->binding, WIRE_P2_COMPACT_QUERY, number, NULL, 0U) != 0 ||
        i2c_exchange(ticks, records, NULL, query, sizeof(query), start, THREE_TIMEOUT_MS) != 0 ||
        i2c_exchange(ticks, records, reply, NULL, sizeof(reply), start, THREE_TIMEOUT_MS) != 0 ||
        wire_p2_compact_decode(&decoded, reply, sizeof(reply), round->binding) != 0 ||
        decoded.tag != WIRE_P2_COMPACT_STATUS || decoded.step != number ||
        decoded.body_length != 8U + MATERIAL_SLOTS) { return -1; }
    for (i = 0U; i < 8U; ++i) { base = (base << 8) | decoded.body[i]; }
    if (base != round->step) { return -1; }
    for (i = 0U; i < MATERIAL_SLOTS; ++i) {
        if (decoded.body[8U + i] != (i < stock ? 0x8fU : 0U)) { return -1; }
    }
    ++records->credit_queries;
    return (int)(MATERIAL_SLOTS - stock);
}

static int run(const volatile uint32_t *ticks, volatile ThreeClientRecords *records)
{
    ClientRound round;
    ClientInputFrames frames;
    /* Keep UART buffers alive through terminal abort if another lane fails first. */
    static uint8_t tx[THREE_UART_IN], rx[THREE_UART_OUT];
    uint8_t result[WIRE_P2_COMPACT_RESULT_BYTES];
    uint8_t ack[THREE_UART_OUT - 2U];
    unsigned row, next_material = MATERIAL_SLOTS, credit = 0U;
    uint64_t query_number = 1U;
    if (client_replay_init(&round) != REPLAY_OK) { return FAIL_INIT; }
    three_boot_frame(tx, THREE_HELLO, round.binding, 32U);
    three_boot_frame(ack, THREE_ACK, round.binding, 16U);
    if (client_uart_seal(tx, sizeof(tx)) != 0 ||
        client_link_uart_rx(rx, sizeof(rx), *ticks, THREE_BOOT_TIMEOUT_MS) != 0 ||
        client_link_uart_tx(tx, sizeof(tx), *ticks, THREE_TIMEOUT_MS) != 0 ||
        wait_lane(LINK_UART_TX, ticks) != LINK_DONE || client_link_release(LINK_UART_TX) != 0 ||
        wait_lane(LINK_UART_RX, ticks) != LINK_DONE || client_link_release(LINK_UART_RX) != 0 ||
        client_uart_check(rx, sizeof(rx)) != 0 || memcmp(rx, ack, sizeof(ack)) != 0) { return FAIL_HELLO; }

    for (row = 0U; row < MATERIAL_SLOTS; ++row) {
        if (preload(ticks, records, &round, row) != 0) { return FAIL_PRELOAD; }
    }
    if (query_credit(ticks, records, &round, query_number++, MATERIAL_SLOTS) != 0) { return FAIL_CREDIT; }
    if (client_replay_prepare(&round) != REPLAY_OK) { return FAIL_INIT; }
    records->min_stock = MATERIAL_SLOTS;

    for (row = 0U; row < CLIENT_REPLAY_STEPS; ++row) {
        int32_t y[2];
        int64_t expected, output;
        uint32_t start, elapsed;
        unsigned stock;
        if (client_replay_vector(row, y, &expected) != 0) { return FAIL_INIT; }
        if (next_material <= row) { return FAIL_REFILL; }
        start = *ticks;
        if (client_round_begin(&round, y, start, THREE_TIMEOUT_MS, &frames) != 0) { return FAIL_SEND; }
        memcpy(tx, frames.p1, sizeof(frames.p1));
        if (client_uart_seal(tx, sizeof(tx)) != 0 ||
            client_link_uart_rx(rx, sizeof(rx), start, THREE_TIMEOUT_MS) != 0 ||
            client_link_uart_tx(tx, sizeof(tx), start, THREE_TIMEOUT_MS) != 0 ||
            i2c_exchange(ticks, records, NULL, frames.p2, sizeof(frames.p2), start, THREE_TIMEOUT_MS) != 0 ||
            wait_lane(LINK_UART_TX, ticks) != LINK_DONE || client_link_release(LINK_UART_TX) != 0) { return FAIL_SEND; }
        if (wait_lane(LINK_UART_RX, ticks) != LINK_DONE || client_link_release(LINK_UART_RX) != 0 ||
            client_uart_check(rx, sizeof(rx)) != 0 ||
            client_round_result(&round, WIRE_P1, rx, sizeof(rx) - 2U, 1, *ticks) != 1) { return FAIL_P1_RESULT; }
        if (i2c_exchange(ticks, records, result, NULL, sizeof(result), start, THREE_TIMEOUT_MS) != 0 ||
            client_round_result(&round, WIRE_P2, result, sizeof(result), 1, *ticks) != 1) { return FAIL_P2_RESULT; }
        if (client_round_take(&round, *ticks, INT64_C(42949672960), &output) != 1 ||
            output != expected) { return FAIL_RECONSTRUCT; }
        elapsed = *ticks - start;
        records->result_ms[row] = (uint16_t)elapsed;
        if (elapsed > records->max_round_ms) { records->max_round_ms = elapsed; }
        records->output_q32[row] = output;
        records->completed = row + 1U;
        stock = next_material - (row + 1U);
        if (next_material < CLIENT_REPLAY_STEPS) {
            if (stock < records->min_stock) { records->min_stock = stock; }
            if (stock <= LOW_WATERMARK && credit == 0U) {
                int granted = query_credit(ticks, records, &round, query_number++, stock);
                if (granted <= 0) { return FAIL_CREDIT; }
                credit = (unsigned)granted;
            }
            if (credit != 0U) {
                if (preload(ticks, records, &round, next_material) != 0) { return FAIL_REFILL; }
                ++next_material;
                --credit;
                ++records->replenished;
            }
        }
        if (row + 1U < CLIENT_REPLAY_STEPS) {
            if (client_replay_prepare(&round) != REPLAY_OK) { return FAIL_INIT; }
            elapsed = *ticks - start;
            records->client_ready_ms[row] = (uint16_t)elapsed;
            records->ready_completed = row + 1U;
            if (elapsed > records->max_client_ready_ms) { records->max_client_ready_ms = elapsed; }
        }
    }
    return 0;
}

int three_client_run(const volatile uint32_t *ticks, volatile ThreeClientRecords *records, uint32_t i2c_hz)
{
    int initialized = client_link_init(i2c_hz) == 0;
    if (initialized) { records->i2c_hz = i2c_hz; }
    int status = initialized ? run(ticks, records) : FAIL_INIT;
    records->failure = (uint32_t)status;
    records->link_error = client_link_error();
    if (initialized) { client_link_abort(); }
    return status;
}

static void send_number(void (*send)(const char *), uint64_t value)
{
    char digits[21];
    unsigned at = sizeof(digits) - 1U;
    digits[at] = '\0';
    do {
        digits[--at] = (char)('0' + value % 10U);
        value /= 10U;
    } while (value != 0U);
    send(digits + at);
}

void three_client_export(const volatile ThreeClientRecords *records, void (*send)(const char *))
{
    unsigned row;
    send("i2c_hz,completed,failure,link_error,credit_queries,refilled,min_stock,address_retries\r\n");
    send_number(send, records->i2c_hz); send(",");
    send_number(send, records->completed); send(",");
    send_number(send, records->failure); send(",");
    send_number(send, records->link_error); send(",");
    send_number(send, records->credit_queries); send(",");
    send_number(send, records->replenished); send(",");
    send_number(send, records->min_stock); send(",");
    send_number(send, records->address_retries); send("\r\n");
    send("step,output_q32,result_ms,client_ready_ms\r\n");
    for (row = 0U; row < records->completed; ++row) {
        int64_t output = records->output_q32[row];
        send_number(send, THREE_FIRST + row); send(",");
        if (output < 0) { send("-"); }
        send_number(send, output < 0 ? 0U - (uint64_t)output : (uint64_t)output); send(",");
        send_number(send, records->result_ms[row]); send(",");
        if (row < records->ready_completed) { send_number(send, records->client_ready_ms[row]); }
        send("\r\n");
    }
    send("END THREE BOARD RECORDS\r\n");
}
