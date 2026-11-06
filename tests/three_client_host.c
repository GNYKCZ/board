#include "three_client.h"
#include "client_link.h"
#include <string.h>

static volatile uint32_t ticks;
static uint8_t *buffers[LINK_LANES];
static uint16_t lengths[LINK_LANES];
static uint32_t starts[LINK_LANES], budgets[LINK_LANES];
static enum ClientLinkState states[LINK_LANES];
static enum ClientLinkError error;
static unsigned i2c_read;
static void (*advance)(uint32_t);
volatile ThreeClientRecords records;

int client_link_init(uint32_t rate)
{
    return rate == 100000U || rate == 300000U ? 0 : -1;
}

static int arm(unsigned lane, const uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout)
{
    if (error != LINK_NO_ERROR || states[lane] != LINK_IDLE) { return -1; }
    buffers[lane] = (uint8_t *)data;
    lengths[lane] = length;
    starts[lane] = now;
    budgets[lane] = timeout;
    states[lane] = LINK_ACTIVE;
    return 0;
}

int client_link_uart_tx(const uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout)
{ return arm(LINK_UART_TX, data, length, now, timeout); }
int client_link_uart_rx(uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout)
{ return arm(LINK_UART_RX, data, length, now, timeout); }
int client_link_i2c_write(const uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout)
{ i2c_read = 0U; return arm(LINK_I2C, data, length, now, timeout); }
int client_link_i2c_read(uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout)
{ i2c_read = 1U; return arm(LINK_I2C, data, length, now, timeout); }
void client_link_poll(uint32_t now)
{
    unsigned i;
    for (i = 0U; i < LINK_LANES; ++i) {
        if (states[i] == LINK_ACTIVE && now - starts[i] >= budgets[i]) {
            client_link_abort();
            error = LINK_TIMEOUT;
            break;
        }
    }
    advance(++ticks);
}
enum ClientLinkState client_link_state(enum ClientLinkLane lane) { return states[lane]; }
enum ClientLinkError client_link_error(void) { return error; }
int client_link_release(enum ClientLinkLane lane)
{
    if (states[lane] != LINK_DONE && states[lane] != LINK_ADDRESS_NACK) { return -1; }
    states[lane] = LINK_IDLE;
    return 0;
}
void client_link_abort(void)
{
    unsigned i;
    for (i = 0U; i < LINK_LANES; ++i) { states[i] = LINK_FAULT; }
    if (error == LINK_NO_ERROR) { error = LINK_CANCELLED; }
}
int run_client(void (*pump)(uint32_t), uint32_t rate)
{
    advance = pump;
    ticks = 0U;
    error = LINK_NO_ERROR;
    memset(states, 0, sizeof(states));
    memset((void *)&records, 0, sizeof(records));
    return three_client_run(&ticks, &records, rate);
}
unsigned link_pending(unsigned lane) { return states[lane] == LINK_ACTIVE ? lengths[lane] : 0U; }
unsigned link_i2c_read(void) { return i2c_read; }
const uint8_t *link_buffer(unsigned lane) { return buffers[lane]; }
void link_complete(unsigned lane, const uint8_t *data)
{
    if (data != NULL) { memcpy(buffers[lane], data, lengths[lane]); }
    states[lane] = LINK_DONE;
}
void link_nack(void) { states[LINK_I2C] = LINK_ADDRESS_NACK; }
