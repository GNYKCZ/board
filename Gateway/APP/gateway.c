#include "gateway.h"
#include "gateway_config.h"
#include "board.h"
#include "timebase.h"
#include "records.h"
#include "usart1_debug.h"
#include "usart2_p1.h"
#include "field.h"
#include "wire.h"
#include "public_replay.h"
#include "dealer_test.h"
#include "uart_link_test.h"
#include "refill.h"
#include "p1_link.h"
#include "three_board_test.h"
#include <string.h>

typedef struct {
    GatewayLinkRequest request;
    uint8_t response[WIRE_P2_COMPACT_RESULT_BYTES];
    size_t length;
    unsigned pending, acquired, completed;
} GatewayPending;
static struct {
    GatewaySession session;
    ClientRound round;
    MaterialRefill cache;
    ClientDealer dealer;
    GatewayLinkDriver driver;
    GatewayPending links[GW_PORTS];
    enum GatewayFlow state;
    uint32_t started, maintenance_started;
    uint64_t dealer_step, output_step;
    int64_t output;
    unsigned bound, generating, output_taken, target_stock, prequery;
} business;
/* Not reset on session reload, so an old completion cannot match a new request. */
static uint32_t next_token;
static unsigned hardware_ready;
volatile GatewayCommand g_gateway_command;
static int business_poll(uint32_t now);

static void dispatch_command(uint32_t now)
{
    int result = -1;
    uint64_t step;
    int64_t output;
    int32_t y[2];
    if (g_gateway_command.state != GW_COMMAND_PENDING) { return; }
    switch (g_gateway_command.kind) {
    case GW_COMMAND_START:
        result = Gateway_LoadSession(g_gateway_command.config, g_gateway_command.driver, now);
        break;
    case GW_COMMAND_SAMPLE:
        y[0] = g_gateway_command.y_q16[0]; y[1] = g_gateway_command.y_q16[1];
        result = Gateway_SubmitMeasurement(g_gateway_command.step, y, g_gateway_command.sample_ms, now);
        break;
    case GW_COMMAND_TAKE_OUTPUT:
        result = Gateway_TakeOutput(&step, &output, now);
        if (result == 1) { g_gateway_command.step = step; g_gateway_command.output_q32 = output; }
        break;
    case GW_COMMAND_APPLIED:
        result = Gateway_ConfirmApplied(g_gateway_command.step, g_gateway_command.accepted, now);
        break;
    case GW_COMMAND_STOP:
        Gateway_StopSession();
        result = 0;
        break;
    }
    g_gateway_command.result = result;
    g_gateway_command.state = GW_COMMAND_DONE;
}

#if GW_TEST_PUBLIC_REPLAY
static ClientRound public_round;
static uint32_t next_public;
#endif

void Gateway_Init(void)
{
    Records_Init();
    memset((void *)&g_gateway_command, 0, sizeof(g_gateway_command));
    hardware_ready = 0U;
    if (GatewayBoard_Init() != 0) { Records_Fail(1U); Records_Freeze(); return; }
    if (field_self_test() != 0U || wire_self_test() != 0U) { Records_Fail(3U); Records_Freeze(); return; }
    hardware_ready = 1U;
    g_gateway_records.status = GW_READY;
#if GW_TEST_THREE_BOARD
    Records_Progress(PROGRESS_INIT);
    if (ThreeBoardTest_Prepare(g_gateway_ms)!=0) { Records_Fail(4U); Records_Freeze(); return; }
#endif
#if GW_TEST_PUBLIC_REPLAY
    if (client_replay_init(&public_round) != REPLAY_OK) { Records_Fail(10U); return; }
    next_public = g_gateway_ms + GW_PUBLIC_PERIOD_MS;
#endif
#if GW_TEST_DEALER
    if (DealerTest_Init(g_gateway_ms) != 0) { Records_Fail(20U); return; }
#endif
#if GW_TEST_UART
    UartLinkTest_Init(g_gateway_ms);
#endif
#if GW_TEST_PUBLIC_REPLAY || GW_TEST_DEALER || GW_TEST_UART
    g_gateway_records.status = GW_TESTING;
#endif
}

int Gateway_Poll(void)
{
    unsigned complete = 1U;
    int immediate = 0;
    USART1Debug_Poll();
#if GW_TEST_THREE_BOARD
    (void)ThreeBoardTest_Poll(g_gateway_ms);
#endif
    dispatch_command(g_gateway_ms);
    if (business.state >= GW_FLOW_BIND && business.state <= GW_FLOW_MAINTENANCE) {
        return business_poll(g_gateway_ms);
    }
    if (g_gateway_records.status != GW_TESTING) { return 0; }
#if GW_TEST_PUBLIC_REPLAY
    if (g_gateway_records.public_completed < GW_PUBLIC_STEPS) {
        uint32_t now = g_gateway_ms;
        if ((int32_t)(now - next_public) >= 0) {
            int64_t output;
            if (client_replay_prepare(&public_round) != REPLAY_OK ||
                client_replay_step(&public_round, g_gateway_records.public_completed, now, &output) != REPLAY_OK) {
                Records_Fail(11U); return 0;
            }
            g_gateway_records.public_output_q32[g_gateway_records.public_completed++] = output;
            next_public = g_gateway_ms + GW_PUBLIC_PERIOD_MS;
        }
        complete = 0U;
    }
#endif
#if GW_TEST_DEALER
    {
        int status = DealerTest_Poll(g_gateway_ms);
        g_gateway_records.dealer_completed = g_dealer_test.completed;
        g_gateway_records.dealer_max_group_ms = g_dealer_test.max_group_ms;
        if (status < 0) { Records_Fail(21U); return 0; }
        if (status == 0) { complete = 0U; immediate = 1; }
    }
#endif
#if GW_TEST_UART
    {
        int status = UartLinkTest_Poll(g_gateway_ms);
        g_gateway_records.uart_completed = UartLinkTest_Completed();
        if (status < 0) { GatewayUart2_Stop(); Records_Fail(30U); return 0; }
        if (status == 0) { complete = 0U; }
    }
#endif
    if (complete) { g_gateway_records.status = GW_PASS; }
    return immediate;
}

static void flow(enum GatewayFlow state)
{
    business.state = state;
    g_gateway_business_records.phase = state;
}

static void wipe(void *memory, size_t length)
{
    volatile uint8_t *data = (volatile uint8_t *)memory;
    size_t i;
    for (i = 0U; i < length; ++i) { data[i] = 0U; }
}

static void clear_sensitive(void)
{
    business.driver.stop(business.driver.context);
    session_stop(&business.session);
    client_dealer_clear(&business.dealer);
    wipe(&business.round, sizeof(business.round));
    wipe(&business.cache, sizeof(business.cache));
    wipe(business.links, sizeof(business.links));
}

static int business_fail(unsigned reason, uint32_t now)
{
    unsigned port;
    if (business.state == GW_FLOW_FAULT) { return -1; }
    g_gateway_business_records.first_error = reason;
    g_gateway_business_records.fault_ms = now;
    g_gateway_business_records.fault_phase = business.state;
    for (port = 0U; port < GW_PORTS; ++port) {
        if (business.links[port].pending) { g_gateway_business_records.pending_mask |= 1U << port; }
    }
    flow(GW_FLOW_FAULT);
    clear_sensitive();
    Records_Fail(100U + reason);
    return -1;
}

static int expired(uint32_t now)
{
    if (business.state == GW_FLOW_ROUND || business.state == GW_FLOW_APPLY) {
        return now - g_gateway_business_records.sample_ms >= business.session.round_budget_ms;
    }
    if (business.state == GW_FLOW_BIND || business.state == GW_FLOW_PRELOAD) {
        return now - business.started >= business.session.startup_budget_ms;
    }
    if (business.state == GW_FLOW_MAINTENANCE) {
        return now - business.maintenance_started >= business.session.maintenance_budget_ms;
    }
    return 0;
}

static int issue(enum GatewayPort port, enum GatewayIOKind kind, uint16_t tx_length, uint16_t rx_length)
{
    GatewayPending *pending = &business.links[port];
    if (pending->pending || next_token == UINT32_MAX) { return -1; }
    memset(pending, 0, sizeof(*pending));
    pending->request.kind = kind;
    pending->request.token = ++next_token;
    pending->request.step = business.round.step;
    pending->request.tx_length = tx_length;
    pending->request.rx_length = rx_length;
    memcpy(pending->request.binding, business.session.binding, 32U);
    pending->pending = 1U;
    return 0;
}

enum GatewayFlow Gateway_State(void) { return business.state; }

const GatewayLinkRequest *Gateway_NextRequest(enum GatewayPort port)
{
    GatewayPending *pending;
    if ((unsigned)port >= GW_PORTS) { return NULL; }
    pending = &business.links[port];
    if (!pending->pending || pending->acquired) { return NULL; }
    pending->acquired = 1U;
    return &pending->request;
}

int Gateway_LinkComplete(enum GatewayPort port, uint32_t token, const uint8_t *data,
                         size_t length, int normal_end, uint32_t now)
{
    GatewayPending *pending;
    if (business.state < GW_FLOW_BIND || business.state > GW_FLOW_MAINTENANCE) { return -1; }
    if ((unsigned)port >= GW_PORTS) { return business_fail(GW_BUS_LINK, now); }
    g_gateway_business_records.event_port = port;
    g_gateway_business_records.event_kind = business.links[port].request.kind;
    g_gateway_business_records.event_token = token;
    if (expired(now)) { return business_fail(GW_BUS_TIMEOUT, now); }
    pending = &business.links[port];
    if (!pending->pending || !pending->acquired || pending->completed ||
        token != pending->request.token || normal_end != 1 ||
        length != pending->request.rx_length || length > sizeof(pending->response) ||
        (length != 0U && data == NULL)) { return business_fail(GW_BUS_LINK, now); }
    if (length) { memcpy(pending->response, data, length); }
    pending->length = length;
    pending->completed = 1U;
    return 0;
}

int Gateway_LoadSession(const GatewaySessionConfig *config, const GatewayLinkDriver *driver, uint32_t now)
{
    if (!hardware_ready || Records_ExportBusy() || driver == NULL || driver->poll == NULL || driver->stop == NULL ||
        (business.state != GW_FLOW_OFF && business.state != GW_FLOW_DONE && business.state != GW_FLOW_STOPPED) ||
        (g_gateway_records.status != GW_READY && g_gateway_records.status != GW_PASS)) { return -1; }
    memset(&business, 0, sizeof(business));
    if (session_configure(&business.session, config) != 0) { return -1; }
    business.driver = *driver;
    /* Rebinding also clears stale hardware requests before new buffers exist. */
    business.driver.stop(business.driver.context);
    Records_Init();
    memset((void *)&g_gateway_business_records, 0, sizeof(g_gateway_business_records));
    client_round_init(&business.round, business.session.binding, business.session.first_step);
    refill_init(&business.cache, business.session.first_step, business.session.end_step);
    business.started = now;
    business.target_stock = (unsigned)(config->steps < REFILL_SLOTS ? config->steps : REFILL_SLOTS);
    business.prequery = 1U;
    g_gateway_business_records.min_stock = business.target_stock;
    g_gateway_business_records.step = business.round.step;
    g_gateway_records.status = GW_RUNNING;
    flow(GW_FLOW_BIND);
    if (issue(GW_PORT_P1, GW_IO_BIND, 0U, 32U) != 0 ||
        issue(GW_PORT_P2, GW_IO_BIND, 0U, 32U) != 0) { return business_fail(GW_BUS_LINK, now); }
    return 0;
}

void Gateway_StopSession(void)
{
    flow(GW_FLOW_STOPPED);
    if (business.session.active) { clear_sensitive(); }
    if (hardware_ready) { g_gateway_records.status = GW_READY; }
}
void Gateway_RenewStartupWait(uint32_t now)
{
    if (business.state==GW_FLOW_BIND) { business.started=now; }
}

int Gateway_SubmitMeasurement(uint64_t step, const int32_t y_q16[2], uint32_t sample_ms, uint32_t now)
{
    ClientInputFrames frames;
    GatewayLinkRequest *request;
    if (business.state != GW_FLOW_READY || y_q16 == NULL) { return -1; }
    if (step != business.round.step || business.cache.stock == 0U) { return business_fail(GW_BUS_SEQUENCE, now); }
    if (now - sample_ms >= business.session.round_budget_ms) { return business_fail(GW_BUS_TIMEOUT, now); }
    if (client_round_begin(&business.round, y_q16, sample_ms, business.session.round_budget_ms, &frames) != 0) {
        return business_fail(GW_BUS_SEQUENCE, now);
    }
    g_gateway_business_records.sample_ms = sample_ms;
    Records_TraceBegin(step, y_q16, sample_ms, business.session.round_budget_ms);
    g_gateway_business_records.step = step;
    g_gateway_business_records.received_mask = 0U;
    business.output_taken = 0U;
    flow(GW_FLOW_ROUND);
    if (issue(GW_PORT_P1, GW_IO_INPUT, CLIENT_UART_INPUT_BYTES, CLIENT_UART_RESULT_BYTES) != 0 ||
        issue(GW_PORT_P2, GW_IO_PERMIT, sizeof(frames.p2), 0U) != 0) { return business_fail(GW_BUS_LINK, now); }
    request = &business.links[GW_PORT_P1].request;
    memcpy(request->tx, frames.p1, sizeof(frames.p1));
    if (client_uart_seal(request->tx, request->tx_length) != 0) { return business_fail(GW_BUS_LINK, now); }
    memcpy(business.links[GW_PORT_P2].request.tx, frames.p2, sizeof(frames.p2));
    return 0;
}

int Gateway_TakeOutput(uint64_t *step, int64_t *output_q32, uint32_t now)
{
    if (business.state != GW_FLOW_APPLY || business.output_taken || step == NULL || output_q32 == NULL) { return 0; }
    if (expired(now)) { return business_fail(GW_BUS_TIMEOUT, now); }
    *step = business.output_step;
    *output_q32 = business.output;
    business.output_taken = 1U;
    return 1;
}

int Gateway_ConfirmApplied(uint64_t step, int accepted, uint32_t now)
{
    if (business.state != GW_FLOW_APPLY) { return -1; }
    if (expired(now)) { return business_fail(GW_BUS_TIMEOUT, now); }
    if (!business.output_taken || step != business.output_step) { return business_fail(GW_BUS_SEQUENCE, now); }
    if (accepted != 1) { return business_fail(GW_BUS_REJECTED, now); }
    ++g_gateway_business_records.applied;
    Records_TraceApplied(now);
    if (business.round.step == business.session.end_step) {
        flow(GW_FLOW_DONE);
        clear_sensitive();
        g_gateway_records.status = GW_READY;
        return 0;
    }
    business.maintenance_started = now;
    business.target_stock = business.cache.stock;
    business.prequery = 0U;
    if (business.cache.stock <= 2U && business.cache.next_send < business.cache.end) {
        ++business.target_stock;
        business.prequery = 1U;
    }
    flow(GW_FLOW_MAINTENANCE);
    return 0;
}

static int completed(enum GatewayPort port, uint32_t now)
{
    GatewayPending *pending = &business.links[port];
    enum GatewayIOKind kind = pending->request.kind;
    int status;
    if (!pending->pending || !pending->completed) { return 0; }
    g_gateway_business_records.event_port = port;
    g_gateway_business_records.event_kind = kind;
    g_gateway_business_records.event_token = pending->request.token;
    pending->pending = 0U;
    switch (kind) {
    case GW_IO_BIND:
        if (business.state != GW_FLOW_BIND || memcmp(pending->response, business.session.binding, 32U) != 0) {
            return business_fail(GW_BUS_CONFIG, now);
        }
        business.bound |= 1U << port;
        if (business.bound == 3U) { business.started=now; flow(GW_FLOW_PRELOAD); }
        break;
    case GW_IO_INPUT:
        if (business.state != GW_FLOW_ROUND || client_uart_check(pending->response, pending->length) != 0 ||
            client_round_result(&business.round, WIRE_P1, pending->response,
                                pending->length - 2U, 1, now) != 1) { return business_fail(GW_BUS_RESULT, now); }
        g_gateway_business_records.received_mask |= 1U;
        Records_TracePeer(0U, now);
        break;
    case GW_IO_PERMIT:
        if (issue(GW_PORT_P2, GW_IO_RESULT, 0U, WIRE_P2_COMPACT_RESULT_BYTES) != 0) {
            return business_fail(GW_BUS_LINK, now);
        }
        break;
    case GW_IO_RESULT:
        status = client_round_result(&business.round, WIRE_P2, pending->response, pending->length, 1, now);
        if (status < 0) { return business_fail(GW_BUS_RESULT, now); }
        if (status == 1) {
            g_gateway_business_records.received_mask |= 2U;
            Records_TracePeer(1U, now);
            if (refill_consume(&business.cache, business.round.step) != 0) { return business_fail(GW_BUS_CREDIT, now); }
            if (business.cache.stock < g_gateway_business_records.min_stock) {
                g_gateway_business_records.min_stock = business.cache.stock;
            }
        } else if (issue(GW_PORT_P2, GW_IO_RESULT, 0U, WIRE_P2_COMPACT_RESULT_BYTES) != 0) {
            return business_fail(GW_BUS_LINK, now);
        }
        break;
    case GW_IO_MATERIAL:
        if (refill_fragment_sent(&business.cache) != 0) { return business_fail(GW_BUS_MATERIAL, now); }
        ++g_gateway_business_records.fragments_sent;
        break;
    case GW_IO_QUERY:
        if (issue(GW_PORT_P2, GW_IO_CREDIT, 0U, WIRE_P2_COMPACT_STATUS_BYTES) != 0) {
            return business_fail(GW_BUS_LINK, now);
        }
        break;
    case GW_IO_CREDIT:
        if (refill_credit(&business.cache, business.session.binding, pending->response, pending->length) != 0) {
            return business_fail(GW_BUS_CREDIT, now);
        }
        ++g_gateway_business_records.credit_queries;
        business.prequery = 0U;
        break;
    }
    return 0;
}

static int generate_material(uint32_t now)
{
    int status;
    RuntimeCorrection material;
    if (!business.generating && business.cache.next_generate < business.cache.end && refill_space(&business.cache)) {
        const DealerSeed seeds[2] = {
            {business.session.dealer_keys[0], business.session.dealer_digests[0]},
            {business.session.dealer_keys[1], business.session.dealer_digests[1]}};
        business.dealer_step = business.cache.next_generate;
        if (client_dealer_begin(&business.dealer, seeds, business.dealer_step,
                                business.session.random, business.session.random_context) != 0) {
            return business_fail(GW_BUS_MATERIAL, now);
        }
        business.generating = 1U;
    }
    if (!business.generating) { return 0; }
    status = client_dealer_poll(&business.dealer);
    if (status < 0) { return business_fail(GW_BUS_MATERIAL, now); }
    if (status == 1) {
        int stored = client_dealer_take(&business.dealer, &material);
        if (stored == 0) { stored = refill_store(&business.cache, business.dealer_step, &material); }
        wipe(&material, sizeof(material));
        if (stored != 0) {
            return business_fail(GW_BUS_MATERIAL, now);
        }
        business.generating = 0U;
        ++g_gateway_business_records.generated;
    }
    return 1;
}

static int maintain(uint32_t now)
{
    GatewayLinkRequest *request;
    MaterialRefill *cache = &business.cache;
    if (business.links[GW_PORT_P2].pending) { return 0; }
    if (business.prequery || cache->provisional) {
        if (issue(GW_PORT_P2, GW_IO_QUERY, WIRE_P2_COMPACT_OVERHEAD, 0U) != 0 ||
            refill_encode_query(cache, business.session.binding, business.links[GW_PORT_P2].request.tx) != 0) {
            return business_fail(GW_BUS_CREDIT, now);
        }
        return 1;
    }
    if (cache->stock < business.target_stock) {
        RefillSlot *slot = &cache->slots[(unsigned)(cache->next_send % REFILL_SLOTS)];
        if (slot->state != 1U || slot->step != cache->next_send) { return 0; }
        if (issue(GW_PORT_P2, GW_IO_MATERIAL, WIRE_P2_COMPACT_MAX_BYTES, 0U) != 0) {
            return business_fail(GW_BUS_LINK, now);
        }
        request = &business.links[GW_PORT_P2].request;
        request->step = cache->next_send;
        if (refill_encode_fragment(cache, business.session.binding, request->tx) != 0) {
            return business_fail(GW_BUS_MATERIAL, now);
        }
        return 1;
    }
    if (business.round.prepared) {
        g_gateway_business_records.prepared_ms = now;
        Records_TracePrepared(now, cache->stock);
        flow(GW_FLOW_READY);
        return 1;
    }
    return 0;
}

static int business_poll(uint32_t now)
{
    int work;
    if (expired(now)) { business_fail(GW_BUS_TIMEOUT, now); return 0; }
    work = business.driver.poll(business.driver.context, now);
    if (business.state == GW_FLOW_FAULT) { return 0; }
    if (completed(GW_PORT_P2, now) != 0 || completed(GW_PORT_P1, now) != 0) { return 0; }
    if (business.state==GW_FLOW_BIND) { return work; }
    if (business.state == GW_FLOW_ROUND && business.round.received == 3U) {
        business.output_step = business.round.step;
        if (client_round_take(&business.round, now, business.session.output_limit_q32, &business.output) != 1) {
            business_fail(GW_BUS_RESULT, now); return 0;
        }
        g_gateway_business_records.published_step = business.output_step;
        g_gateway_business_records.result_ms = now;
        Records_TraceOutput(business.output, now);
        flow(GW_FLOW_APPLY);
    }
    if (!business.round.active && !business.round.prepared && business.round.step < business.session.end_step) {
        if (client_round_prepare(&business.round, business.session.measurement_key) != 0) {
            business_fail(GW_BUS_MATERIAL, now); return 0;
        }
    }
    {
        int generated = generate_material(now);
        if (generated < 0) { return 0; }
        work |= generated;
    }
    if (business.state == GW_FLOW_PRELOAD || business.state == GW_FLOW_MAINTENANCE) {
        int status = maintain(now);
        if (status < 0) { return 0; }
        work |= status;
    }
    return work;
}
