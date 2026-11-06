/* Real production arithmetic/runtime/P2 material receiver, without MCU registers. */
#include "gateway_peer_model.h"
#include "round_runtime.h"
#include "p2_client.h"
#include "p1_link.h"
#include "session_wire.h"
#include <assert.h>
#include <string.h>
#include "three_session.inc"
#include "three_peer_data.inc"

static RoundRuntime rt[2];
static MaterialPool pool;
static P2Client client;
static uint8_t suffix[2][41], p1_reply[43], p2_boot[51];
static unsigned row, input1, input2, p1_available, p1_is_output, p2_boot_pending, compared, displayed;
static FieldElement words[2][49];
static unsigned boot_state[2],p1_reply_length;
static void boot_response(const uint8_t *data,size_t length,unsigned role,uint8_t *out)
{
    BootFrame f;
    assert(boot_decode(&f,data,length,0U,role+1U,three_boot[role])==0);
    if (f.command==BOOT_CONNECT) { boot_state[role]=BOOT_CONNECTED; }
    else if (f.command==BOOT_PEER) { boot_state[role]=BOOT_PEER_OK; }
    else if (f.command==BOOT_PREPARE) { boot_state[role]=BOOT_PREPARED; }
    f.state=boot_state[role]; f.error=0U;
    boot_encode(out,1U,&f,three_boot[role]);
}

static void load(FieldElement *out, const uint8_t *data, unsigned count)
{
    unsigned i;
    for (i = 0U; i < count; ++i) { assert(field_from_bytes_be(out + i, data + i * 16U) == FIELD_OK); }
}
static void prepare(void)
{
    uint8_t prefix[2][WIRE_MAX_TX_BYTES];
    size_t length[2];
    RuntimeCorrection correction;
    unsigned role, i;
    if (row == 24U) { return; }
    for (role = 0U; role < 2U; ++role) { load(words[role], peer_words[role][row], 49U); }
    memcpy(correction.w, words[0] + 36U, 5U * sizeof(FieldElement));
    for (i = 0U; i < 8U; ++i) { correction.masks[i / 2U][i % 2U] = words[0][41U + i]; }
    assert(material_stage(&pool, three_binding, three_first + row, &correction) == 0);
    for (role = 0U; role < 2U; ++role) {
        assert(runtime_start(&rt[role], three_first + row, words[role], words[role] + 30U,
                              prefix[role], sizeof(prefix[role]), &length[role]) == 0);
        assert(runtime_sent(&rt[role], WIRE_PREFIX, three_first + row) == 0);
    }
    for (role = 0U; role < 2U; ++role) {
        assert(runtime_peer(&rt[role], prefix[1U - role], length[1U - role]) == 0);
    }
    assert(p2_client_prepare_measurement(&client, three_first + row) == 0);
    input1 = input2 = 0U;
}

void Peers_Init(void)
{
    FieldElement initial[34];
    unsigned role;
    row = p1_available = p2_boot_pending = compared = displayed = 0U;
    for (role = 0U; role < 2U; ++role) {
        load(initial, peer_initial[role], 34U);
        assert(runtime_init(&rt[role], role ? WIRE_P2 : WIRE_P1, three_first, initial, initial + 30U,
                             role ? NULL : &pool, role ? NULL : three_binding) == 0);
    }
    assert(p2_client_init_compact(&client, &rt[1], three_binding, three_measurement_key) == 0);
    prepare();
    p1_available=0U; p1_is_output=0U; boot_state[0]=boot_state[1]=0U;
    p1_reply_length=27U;
}

static void calculate(void)
{
    uint8_t frame[2][WIRE_MAX_TX_BYTES];
    size_t length[2], size;
    unsigned role, i;
    if (!input1 || !input2) { return; }
    input1 = input2 = 0U;
    for (role = 0U; role < 2U; ++role) { assert(runtime_sent(&rt[role], WIRE_SUFFIX, three_first + row) == 0); }
    for (role = 0U; role < 2U; ++role) { assert(runtime_peer(&rt[role], suffix[1U - role], 41U) == 0); }
    assert(runtime_emit(&rt[1], WIRE_TRUNCATION, frame[1], sizeof(frame[1]), &size) == 0);
    assert(runtime_sent(&rt[1], WIRE_TRUNCATION, three_first + row) == 0);
    assert(runtime_peer(&rt[0], frame[1], size) == 0);
    for (role = 0U; role < 2U; ++role) {
        assert(runtime_emit(&rt[role], WIRE_READY, frame[role], sizeof(frame[role]), &length[role]) == 0);
        assert(runtime_sent(&rt[role], WIRE_READY, three_first + row) == 0);
    }
    for (role = 0U; role < 2U; ++role) { assert(runtime_peer(&rt[role], frame[1U-role], length[1U-role]) == 0); }
    for (i = 0U; i < 5U; ++i) {
        FieldElement sum;
        uint8_t encoded[16];
        assert(field_add(&sum, i == 4U ? &rt[0].output : &rt[0].state[i],
                               i == 4U ? &rt[1].output : &rt[1].state[i]) == FIELD_OK);
        assert(field_to_bytes_be(encoded, &sum) == FIELD_OK);
        assert(memcmp(encoded, peer_expected[row] + i * 16U, 16U) == 0);
        ++compared;
    }
    assert(runtime_emit(&rt[0], WIRE_OUTPUT, p1_reply, 25U, &size) == 0 && size == 25U);
    assert(client_uart_seal(p1_reply, 27U) == 0);
    assert(p2_client_publish(&client) == 0);
    p1_reply_length=27U; p1_available = 1U; p1_is_output = 1U;
}
static void next(void)
{
    if (runtime_ready_to_start(&rt[0]) && runtime_ready_to_start(&rt[1])) { ++row; prepare(); }
}
void Peers_P1Write(const uint8_t *data, size_t length)
{
    size_t size;
    assert(length == 43U && client_uart_check(data, length) == 0);
    if (data[0]==BOOT_REQUEST) {
        boot_response(data,length,0U,p1_reply); p1_reply_length=43U;
        p1_available=1U; p1_is_output=0U;
    } else if (data[0] == GW_BOOT_HELLO) {
        assert(memcmp(data + 9U, three_boot[0], 32U) == 0);
        memcpy(p1_reply, data, 9U); p1_reply[0] = GW_BOOT_ACK;
        memcpy(p1_reply + 9U, three_boot[0], 16U);
        assert(client_uart_seal(p1_reply, 27U) == 0);
        p1_available = 1U; p1_is_output = 0U;
    } else if (data[0] == GW_TERMINAL) {
        assert(row == 24U && memcmp(data + 9U, three_manifest, 16U) == 0 && data[25] == 1U);
        assert(data[26] == 0U && data[27] == 24U);
        memcpy(p1_reply, data, 25U); p1_reply[0] = GW_TERMINAL_ACK;
        assert(client_uart_seal(p1_reply, 27U) == 0);
        p1_reply_length=27U; displayed = p1_available = 1U; p1_is_output = 0U;
    } else {
        assert(data[0] == WIRE_INPUT && row < 24U);
        assert(runtime_input(&rt[0], data, 41U, suffix[0], sizeof(suffix[0]), &size) == 0 && size == 41U);
        input1 = 1U;
        calculate();
    }
}
int Peers_P1Read(uint8_t *out, size_t length)
{
    if (!p1_available) { return 0; }
    assert(length == p1_reply_length);
    memcpy(out, p1_reply, length);
    p1_available = 0U;
    if (p1_is_output) { assert(runtime_sent(&rt[0], WIRE_OUTPUT, three_first + row) == 0); next(); }
    return 1;
}
void Peers_P2Write(const uint8_t *data, size_t length)
{
    WireFrame frame;
    size_t size;
    int status;
    if (data[0]==BOOT_REQUEST) {
        boot_response(data,length,1U,p2_boot); p2_boot_pending=1U; return;
    }
    assert(wire_p2_compact_decode(&frame, data, length, three_binding) == 0);
    if (frame.tag == GW_BOOT_HELLO) {
        assert(length == 51U && memcmp(frame.body, three_boot[1], 32U) == 0);
        assert(wire_p2_compact_encode(p2_boot, sizeof(p2_boot), three_binding, GW_BOOT_ACK,
                                      three_first, three_boot[1], 32U) == 0);
        p2_boot_pending = 1U; return;
    }
    status = p2_client_receive(&client, data, length);
    assert(status >= 0);
    if (status == 1) {
        assert(p2_client_apply_input(&client, suffix[1], sizeof(suffix[1]), &size) == 0 && size == 41U);
        input2 = 1U; calculate();
    }
}
int Peers_P2Read(uint8_t *out, size_t length)
{
    size_t actual;
    const uint8_t *bytes;
    int status;
    if (p2_boot_pending) {
        assert(length == 43U || length==51U);
        memcpy(out, p2_boot, length); p2_boot_pending = 0U; return 1;
    }
    if (!client.status_pending && !client.result_pending) { return 0; }
    bytes = p2_client_read_begin(&client, &actual);
    assert(bytes != NULL && actual == length);
    memcpy(out, bytes, length);
    status = p2_client_read_end(&client, length, 1);
    assert(status >= 0);
    if (status == 1) { next(); }
    return 1;
}
unsigned Peers_Compared(void) { return compared; }
unsigned Peers_PassDisplayed(void) { return displayed; }
