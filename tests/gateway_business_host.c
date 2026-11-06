#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "gateway.h"
#include "records.h"
#include "refill.h"
#include "p1_link.h"
#include "public_replay.h"

typedef struct {
    int32_t y_q16[2];
    int64_t output_q32;
    uint8_t p1_input[CLIENT_P1_INPUT_BYTES], p2_permit[19];
    uint8_t p1_result[CLIENT_P1_RESULT_BYTES], p2_busy[35], p2_result[35];
} ReplayRow;
#include "client_fixture.inc"
#include "business_material.inc"

volatile uint32_t g_gateway_ms;
int GatewayBoard_Init(void) { return 0; }
void USART1Debug_Poll(void) { }

enum Damage { NONE, BINDING, CREDIT_BASE, CREDIT_SLOT, SHORT_WRITE,
              P1_CRC, P2_STEP, TWO_BUSY, NO_P1, NO_ACK, REJECT, RNG_FAIL, STALE_TOKEN };
static enum Damage damage;
static unsigned rng_at, remote_stock, fragment_count, model_round;
static unsigned p1_sent, p2_sent, stops, credit_reads;
static uint64_t remote_base, query_number;
static uint8_t remote_bytes[4][208], masks[4];
static uint64_t remote_steps[4];
static uint32_t last_token;

static int read_random(void *context, uint8_t *out, size_t length)
{
    (void)context;
    if (damage == RNG_FAIL) { return -1; }
    assert(rng_at + length <= sizeof(expected_random));
    memcpy(out, expected_random + rng_at, length);
    rng_at += (unsigned)length;
    return 0;
}

static void stop(void *context)
{
    (void)context;
    ++stops;
}

static void put64(uint8_t *out, uint64_t number)
{
    unsigned i;
    for (i = 8U; i > 0U; --i) { out[i - 1U] = (uint8_t)number; number >>= 8; }
}

static void handle(enum GatewayPort port, uint32_t now)
{
    const GatewayLinkRequest *request;
    uint8_t reply[35] = {0};
    size_t length;
    WireFrame decoded;
    unsigned index, i;
    /* Force opposite result-arrival orders on alternating rounds. */
    if (port == GW_PORT_P1 && Gateway_State() == GW_FLOW_ROUND &&
        (damage == NO_P1 || (!(model_round & 1U) && !p2_sent))) { return; }
    if (port == GW_PORT_P2 && Gateway_State() == GW_FLOW_ROUND &&
        (model_round & 1U) && !p1_sent) { return; }
    request = Gateway_NextRequest(port);
    if (request == NULL) { return; }
    assert(Gateway_NextRequest(port) == NULL); /* One owner per request. */
    last_token = request->token;
    length = request->rx_length;
    switch (request->kind) {
    case GW_IO_BIND:
        memcpy(reply, request->binding, 32U);
        if (damage == BINDING) { reply[0] ^= 1U; }
        break;
    case GW_IO_INPUT:
        assert(port == GW_PORT_P1 && request->tx_length == 43U && length == 27U);
        assert(memcmp(request->tx, replay_rows[model_round].p1_input, 41U) == 0);
        assert(client_uart_check(request->tx, 43U) == 0);
        memcpy(reply, replay_rows[model_round].p1_result, 25U);
        assert(client_uart_seal(reply, 27U) == 0);
        if (damage == P1_CRC) { reply[26] ^= 1U; }
        p1_sent = 1U;
        break;
    case GW_IO_PERMIT:
        assert(memcmp(request->tx, replay_rows[model_round].p2_permit, 19U) == 0);
        assert(remote_stock != 0U && remote_base == replay_first + model_round);
        break;
    case GW_IO_RESULT:
        memcpy(reply, damage == TWO_BUSY ? replay_rows[model_round].p2_busy :
                                          replay_rows[model_round].p2_result, 35U);
        if (damage == P2_STEP) {
            FieldElement value;
            assert(field_from_bytes_be(&value, reply + 17U) == FIELD_OK);
            assert(wire_p2_compact_result_encode(reply, sizeof(reply), request->binding,
                                                  replay_first + model_round + 1U, &value) == 0);
        }
        if (damage != TWO_BUSY) {
            assert(remote_stock);
            --remote_stock; ++remote_base;
            for (i = 1U; i < 4U; ++i) { masks[i - 1U] = masks[i]; remote_steps[i - 1U] = remote_steps[i]; }
            masks[3] = 0U; remote_steps[3] = 0U;
        }
        p2_sent = 1U;
        break;
    case GW_IO_MATERIAL:
        assert(Gateway_State() == GW_FLOW_PRELOAD || Gateway_State() == GW_FLOW_MAINTENANCE);
        assert(request->tx_length == 71U && request->step >= remote_base && request->step - remote_base < 4U);
        assert(wire_p2_compact_decode(&decoded, request->tx, 71U, request->binding) == 0);
        index = (unsigned)(request->step - remote_base);
        i = decoded.tag - WIRE_P2_COMPACT_FRAGMENT;
        assert(i < 4U && decoded.body_length == 52U && !(masks[index] & (1U << i)));
        memcpy(remote_bytes[index] + i * 52U, decoded.body, 52U);
        masks[index] |= (uint8_t)(1U << i);
        remote_steps[index] = request->step;
        ++fragment_count;
        if (masks[index] == 15U) {
            assert(memcmp(remote_bytes[index], expected_material[request->step - replay_first], 208U) == 0);
            ++remote_stock;
        }
        if (damage == SHORT_WRITE) {
            assert(Gateway_LinkComplete(port, request->token, NULL, 0U, 0, now) == -1);
            return;
        }
        break;
    case GW_IO_QUERY:
        assert(wire_p2_compact_decode(&decoded, request->tx, 19U, request->binding) == 0);
        assert(decoded.tag == WIRE_P2_COMPACT_QUERY);
        assert(decoded.step > query_number);
        query_number = decoded.step;
        break;
    case GW_IO_CREDIT:
        {
            uint8_t body[12];
            put64(body, remote_base + (damage == CREDIT_BASE));
            for (i = 0U; i < 4U; ++i) { body[8U + i] = masks[i] == 15U ? 0x8fU : masks[i]; }
            if (damage == CREDIT_SLOT) { body[11] ^= 1U; }
            assert(wire_p2_compact_encode(reply, sizeof(reply), request->binding,
                                          WIRE_P2_COMPACT_STATUS, query_number, body, sizeof(body)) == 0);
            ++credit_reads;
        }
        break;
    }
    if (damage == STALE_TOKEN) {
        assert(Gateway_LinkComplete(port, request->token + 1U, reply, length, 1, now) == -1);
        return;
    }
    assert(Gateway_LinkComplete(port, request->token, length ? reply : NULL, length, 1, now) == 0);
}

static int poll(void *context, uint32_t now)
{
    (void)context;
    handle(GW_PORT_P1, now);
    if (Gateway_State() != GW_FLOW_FAULT) { handle(GW_PORT_P2, now); }
    return 0;
}

static void initialize(GatewaySessionConfig *config)
{
    unsigned i;
    memset(config, 0, sizeof(*config));
    config->run = replay_run; config->identity = replay_session; config->epoch = replay_epoch;
    config->first_step = replay_first; config->steps = 24U;
    config->output_limit_q32 = replay_limit_q32;
    config->round_budget_ms = 25U;
    config->startup_budget_ms = 10000U;
    config->maintenance_budget_ms = 1000U;
    config->random = read_random;
    for (i = 0U; i < 32U; ++i) {
        config->dealer_keys[0][i] = (uint8_t)i;
        config->dealer_keys[1][i] = (uint8_t)(i + 32U);
        config->measurement_key[i] = (uint8_t)i;
    }
    rng_at = remote_stock = fragment_count = model_round = p1_sent = p2_sent = credit_reads = 0U;
    remote_base = replay_first; query_number = 0U;
    memset(masks, 0, sizeof(masks));
}

static int command(enum GatewayCommandKind kind, uint32_t now)
{
    g_gateway_ms = now;
    g_gateway_command.kind = kind;
    g_gateway_command.state = GW_COMMAND_PENDING;
    Gateway_Poll();
    assert(g_gateway_command.state == GW_COMMAND_DONE);
    return g_gateway_command.result;
}

static void run(enum Damage injected, uint32_t start)
{
    GatewaySessionConfig config;
    const GatewayLinkDriver driver = {poll, stop, NULL};
    unsigned row = 0U, submitted = 0U, outputs = 0U, iteration;
    uint64_t step;
    int64_t output;
    Gateway_StopSession();
    initialize(&config);
    damage = injected;
    g_gateway_ms = start;
    g_gateway_command.config = &config;
    g_gateway_command.driver = &driver;
    assert(command(GW_COMMAND_START, start) == 0);
    if (Gateway_State() != GW_FLOW_FAULT) { assert(Gateway_LoadSession(&config, &driver, start) == -1); }
    for (iteration = 0U; iteration < 30000U; ++iteration) {
        uint32_t now = start + iteration;
        g_gateway_ms = now;
        Gateway_Poll();
        if (Gateway_State() == GW_FLOW_FAULT || Gateway_State() == GW_FLOW_DONE) { break; }
        if (Gateway_State() == GW_FLOW_READY && row < 24U) {
            assert(remote_stock && credit_reads);
            model_round = row;
            p1_sent = p2_sent = 0U;
            g_gateway_command.step = replay_first + row;
            g_gateway_command.y_q16[0] = replay_rows[row].y_q16[0];
            g_gateway_command.y_q16[1] = replay_rows[row].y_q16[1];
            g_gateway_command.sample_ms = now;
            assert(command(GW_COMMAND_SAMPLE, now) == 0);
            assert(Gateway_SubmitMeasurement(replay_first + row, replay_rows[row].y_q16, now, now) == -1);
            ++submitted;
        }
        if (command(GW_COMMAND_TAKE_OUTPUT, now) == 1) {
            step = g_gateway_command.step;
            output = g_gateway_command.output_q32;
            assert(step == replay_first + row && output == replay_rows[row].output_q32);
            ++outputs;
            assert(Gateway_TakeOutput(&step, &output, now) == 0);
            assert(Gateway_State() == GW_FLOW_APPLY);
            if (injected != NO_ACK) {
                int status;
                g_gateway_command.step = step;
                g_gateway_command.accepted = injected != REJECT;
                status = command(GW_COMMAND_APPLIED, now);
                assert(status == (injected == REJECT ? -1 : 0));
                ++row;
            }
        }
    }
    assert(iteration < 30000U);
    if (injected == NONE) {
        assert(Gateway_State() == GW_FLOW_DONE && row == 24U && submitted == 24U && outputs == 24U);
        assert(g_gateway_business_records.applied == 24U && fragment_count == 96U);
        assert(rng_at == sizeof(expected_random));
        assert(g_gateway_business_records.generated == 24U && g_gateway_business_records.first_error == 0U);
    } else {
        static const unsigned expected_error[] = {
            GW_BUS_OK, GW_BUS_CONFIG, GW_BUS_CREDIT, GW_BUS_CREDIT, GW_BUS_LINK,
            GW_BUS_RESULT, GW_BUS_RESULT, GW_BUS_RESULT, GW_BUS_TIMEOUT,
            GW_BUS_TIMEOUT, GW_BUS_REJECTED, GW_BUS_MATERIAL, GW_BUS_LINK
        };
        uint32_t first = g_gateway_business_records.first_error;
        assert(Gateway_State() == GW_FLOW_FAULT && first == expected_error[injected]);
        assert(Gateway_NextRequest(GW_PORT_P1) == NULL && Gateway_NextRequest(GW_PORT_P2) == NULL);
        assert(Gateway_LinkComplete(GW_PORT_P1, last_token, NULL, 0U, 1, g_gateway_ms) == -1);
        assert(g_gateway_business_records.first_error == first);
        if (injected == NO_P1) { assert(g_gateway_business_records.received_mask == 2U); }
        if (injected == NO_ACK) { assert(outputs == 1U && g_gateway_business_records.applied == 0U); }
    }
}

int main(void)
{
    unsigned i;
    GatewaySessionConfig invalid;
    const GatewayLinkDriver driver = {poll, stop, NULL};
    Gateway_Init();
    for (i = 0U; i < 10000U && g_gateway_records.status == GW_TESTING; ++i) {
        g_gateway_ms = i; Gateway_Poll();
    }
    assert(g_gateway_records.status == GW_PASS);
    initialize(&invalid);
    invalid.steps = 0U;
    assert(Gateway_LoadSession(&invalid, &driver, g_gateway_ms) == -1);
    run(NONE, 0U);
    run(NONE, 0xfffffff0U);
    for (i = BINDING; i <= STALE_TOKEN; ++i) { run((enum Damage)i, 0U); }
    assert(stops > 10U);
    puts("Gateway business: 24 outputs, 96 material fragments, both arrival orders, tick wrap and 12 fault scenarios passed");
    return 0;
}
