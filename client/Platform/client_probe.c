#include "client_probe.h"
#include "client_link.h"
#include "client_uart_frame.h"
#include <string.h>

static enum ClientLinkState wait_link(enum ClientLinkLane lane, const volatile uint32_t *ticks)
{
    enum ClientLinkState state;
    do {
        client_link_poll(*ticks);
        state = client_link_state(lane);
    } while (state == LINK_ACTIVE);
    return state;
}

static const char *uart_probe(const volatile uint32_t *ticks)
{
    uint8_t tx[CLIENT_UART_INPUT_BYTES], rx[CLIENT_UART_INPUT_BYTES];
    const FieldElement measurement[2] = { {{0U}}, {{0U}} };
    size_t length;
    if (wire_encode(tx, sizeof(tx), &length, WIRE_CLIENT, WIRE_P1, WIRE_INPUT, 0U,
                    measurement, 2U) != 0 || length + 2U != sizeof(tx) ||
        client_uart_seal(tx, sizeof(tx)) != 0 ||
        client_link_uart_rx(rx, sizeof(rx), *ticks, 25U) != 0 ||
        client_link_uart_tx(tx, sizeof(tx), *ticks, 25U) != 0 ||
        wait_link(LINK_UART_TX, ticks) != LINK_DONE ||
        wait_link(LINK_UART_RX, ticks) != LINK_DONE ||
        client_uart_check(rx, sizeof(rx)) != 0 || memcmp(tx, rx, sizeof(tx)) != 0 ||
        client_link_release(LINK_UART_TX) != 0 || client_link_release(LINK_UART_RX) != 0) {
        return "UART LOOPBACK FAIL\r\n";
    }
    return "UART LOOPBACK PASS\r\n";
}

static const char *i2c_probe(const volatile uint32_t *ticks, const uint8_t binding[32])
{
    uint8_t query[WIRE_P2_COMPACT_OVERHEAD], reply[WIRE_P2_COMPACT_STATUS_BYTES];
    WireFrame decoded;
    enum ClientLinkState state;
    unsigned attempt;
    if (wire_p2_compact_encode(query, sizeof(query), binding, WIRE_P2_COMPACT_QUERY, 1U, NULL, 0U) != 0 ||
        client_link_i2c_write(query, sizeof(query), *ticks, 10U) != 0) { return "I2C WRITE FAIL\r\n"; }
    state = wait_link(LINK_I2C, ticks);
    if (state == LINK_ADDRESS_NACK) {
        (void)client_link_release(LINK_I2C);
        return "I2C WRITE ADDRESS NACK\r\n";
    }
    if (state != LINK_DONE || client_link_release(LINK_I2C) != 0) { return "I2C WRITE FAIL\r\n"; }

    /* The diagnostic retries a rejected read address only. Each attempt ends with STOP. */
    for (attempt = 0U; attempt < 3U; ++attempt) {
        uint32_t now = *ticks;
        while (*ticks == now) {}
        if (client_link_i2c_read(reply, sizeof(reply), *ticks, 10U) != 0) { return "I2C READ FAIL\r\n"; }
        state = wait_link(LINK_I2C, ticks);
        if (state == LINK_DONE) {
            return client_link_release(LINK_I2C) == 0 &&
                   wire_p2_compact_decode(&decoded, reply, sizeof(reply), binding) == 0 &&
                   decoded.tag == WIRE_P2_COMPACT_STATUS && decoded.step == 1U
                   ? "I2C STATUS PASS\r\n" : "I2C STATUS FRAME FAIL\r\n";
        }
        if (state != LINK_ADDRESS_NACK || client_link_release(LINK_I2C) != 0) { return "I2C READ FAIL\r\n"; }
    }
    return "I2C READ ADDRESS NACK\r\n";
}

const char *client_probe(unsigned command, const volatile uint32_t *ticks, const uint8_t binding[32])
{
    const char *result;
    if (client_link_init(100000U) != 0) { return "CLIENT LINK INIT FAIL\r\n"; }
    result = command == 'U' ? uart_probe(ticks) : i2c_probe(ticks, binding);
    client_link_abort();
    return result;
}
