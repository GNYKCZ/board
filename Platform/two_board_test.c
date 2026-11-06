#include "two_board_test.h"
#include "board_transport.h"
#include "test_records.h"
#include "round_runtime.h"
#include <string.h>

volatile TwoBoardTestDiagnostics g_two_board_test;

#if BOARD_TWO_BOARD_TEST || BOARD_THREE_BOARD_TEST
#include "two_board_fixture.inc"
enum { HELLO, PREFIX_P1, PREFIX_P2, SUFFIX_P1, SUFFIX_P2, TRUNCATE,
       READY_P1, READY_P2, SNAPSHOT, WAIT_PERIOD, TERMINAL,
       WAIT_INPUT, BOOT_REPLY, OUTPUT_LINK };
static RoundRuntime runtime;
#if !BOARD_THREE_BOARD_TEST || BOARD_ROLE_P1
static MaterialPool pool;
#endif
#if BOARD_THREE_BOARD_TEST
static FieldElement words[BOARD_ROLE_P1 ? 49 : 36];
#else
static FieldElement words[51];
#endif
static FieldElement own[5], peer[5];
static uint8_t application[WIRE_MAX_TX_BYTES];
static uint8_t deferred[WIRE_MAX_TX_BYTES];
static size_t application_length;
static unsigned armed, export_index;
static uint32_t round_started;
#if BOARD_THREE_BOARD_TEST
#include "client_uart_frame.h"
#include "p2_client.h"
#include "three_board_public.h"
static uint8_t compact_binding[32];
static const uint8_t test_run[16] = {'P','U','B','L','I','C','3','B','O','A','R','D','0','0','0','1'};
#if BOARD_ROLE_P1
static unsigned boot_ack;
#else
static P2Client client;
static unsigned permit_pending;
#endif
#else
static uint32_t next_start;
static const uint8_t test_run[16] = {'P','U','B','L','I','C','2','5','M','S','T','E','S','T','0','1'};
#endif
#if !BOARD_THREE_BOARD_TEST || BOARD_ROLE_P1
static const uint8_t test_binding[32] = {0x74,0x65,0x73,0x74,0x32,0x35};
#endif
static uint8_t export_header[13];
static uint16_t export_crc;

static void terminal(unsigned reason)
{
    if (reason != 0U) {
        g_two_board_test.failure = reason;
        test_records_fail(&g_test_records, reason);
#if BOARD_THREE_BOARD_TEST
#if BOARD_ROLE_P1
        runtime_abort(&runtime);
#else
        p2_client_abort(&client);
#endif
#endif
    }
    Transport_Stop();
    g_two_board_test.phase = TERMINAL;
    /* Both public test boards use USART1 PA9/PA10 through their USB TTL bridge.
     * Client wiring must be disconnected for this two-board test build. */
    {
        GPIO_InitTypeDef pin;
        USART_InitTypeDef serial;
        RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);
        GPIO_StructInit(&pin);
        pin.GPIO_Pin = GPIO_Pin_9; pin.GPIO_Mode = GPIO_Mode_AF_PP; pin.GPIO_Speed = GPIO_Speed_10MHz;
        GPIO_Init(GPIOA, &pin);
        pin.GPIO_Pin = GPIO_Pin_10; pin.GPIO_Mode = GPIO_Mode_IPU;
        GPIO_Init(GPIOA, &pin);
        USART_DeInit(USART1);
        USART_StructInit(&serial);
        serial.USART_BaudRate = 115200U;
        USART_Init(USART1, &serial);
        USART_Cmd(USART1, ENABLE);
    }
    memcpy(export_header, "P2DUMP01", 8U);
    export_header[8] = BOARD_ROLE_P1 ? 1U : 2U;
    export_header[9] = 0U; export_header[10] = 0U;
    export_header[11] = (uint8_t)(TEST_RECORD_IMAGE_BYTES >> 8);
    export_header[12] = (uint8_t)TEST_RECORD_IMAGE_BYTES;
    export_crc = wire_crc16_ccitt_false(g_test_records.bytes, TEST_RECORD_IMAGE_BYTES);
    export_index = 0U;
}

static int load_words(const uint8_t *source, FieldElement *out, unsigned count)
{
    unsigned i;
    for (i = 0U; i < count; ++i) {
        if (field_from_bytes_be(out + i, source + i * FIELD_BYTES) != 0) { return -1; }
    }
    return 0;
}

static int prepare_round(void)
{
    uint64_t step = runtime.step;
    const uint8_t *source = replay_data + (34U + g_two_board_test.row * 51U) * FIELD_BYTES;
    if (load_words(source, words, sizeof(words) / sizeof(words[0])) != 0) { return -1; }
#if BOARD_ROLE_P1
    {
        RuntimeCorrection correction;
        unsigned i;
        for (i = 0U; i < 5U; ++i) { correction.w[i] = words[36U + i]; }
        for (i = 0U; i < 4U; ++i) {
            correction.masks[i][0] = words[41U + i * 2U];
            correction.masks[i][1] = words[42U + i * 2U];
        }
        if (material_stage(&pool, test_binding, step, &correction) != 0) { return -1; }
    }
#endif
#if BOARD_THREE_BOARD_TEST && !BOARD_ROLE_P1
    if (p2_client_prepare_measurement(&client, step) != 0) { return -1; }
#endif
    return runtime_start(&runtime, step, words, words + 30U, application, sizeof(application), &application_length);
}

#if BOARD_THREE_BOARD_TEST
static int arm_client_rx(uint32_t timeout)
{
    return Transport_ClientReceive(BOARD_ROLE_P1 ? THREE_UART_IN : sizeof(g_client_rx), timeout);
}

#if !BOARD_ROLE_P1
static int p2_send(void)
{
    size_t length;
    const uint8_t *frame = p2_client_read_begin(&client, &length);
    if (frame == NULL || length > sizeof(g_client_tx)) { return -1; }
    memcpy(g_client_tx, frame, length);
    return Transport_ClientSend((uint16_t)length, THREE_TIMEOUT_MS);
}

/* Credit and material writes can finish while SPI prepares the next prefix. */
static int service_p2(void)
{
    if (g_transport[TRANSPORT_CLIENT_RX].state == TRANSPORT_DONE) {
        int status = p2_client_receive(&client, g_client_rx, g_transport[TRANSPORT_CLIENT_RX].transferred);
        if (Transport_Release(TRANSPORT_CLIENT_RX) != 0 || status < 0) { return -1; }
        if (status == 1) { permit_pending = 1U; }
        else if (client.status_pending) { return p2_send(); }
        else { return arm_client_rx(g_two_board_test.row == 0U ? THREE_BOOT_TIMEOUT_MS : THREE_TIMEOUT_MS); }
    }
    if (g_transport[TRANSPORT_CLIENT_TX].state == TRANSPORT_DONE) {
        int status = p2_client_read_end(&client, g_transport[TRANSPORT_CLIENT_TX].transferred, 1);
        if (Transport_Release(TRANSPORT_CLIENT_TX) != 0 || status < 0) { return -1; }
        if (status == 1) { return 1; }
        return arm_client_rx(g_two_board_test.row == 0U ? THREE_BOOT_TIMEOUT_MS : THREE_TIMEOUT_MS);
    }
    return 0;
}
#endif

static int wait_input(void)
{
#if BOARD_ROLE_P1
    if (g_transport[TRANSPORT_CLIENT_RX].state != TRANSPORT_DONE) { return 0; }
    if (g_transport[TRANSPORT_CLIENT_RX].transferred != THREE_UART_IN ||
        client_uart_check(g_client_rx, THREE_UART_IN) != 0) { return -1; }
    if (!boot_ack) {
        uint8_t expected[THREE_UART_IN - 2U];
        three_boot_frame(expected, THREE_HELLO, compact_binding, 32U);
        if (memcmp(expected, g_client_rx, sizeof(expected)) != 0) { return -1; }
        three_boot_frame(g_client_tx, THREE_ACK, compact_binding, 16U);
        if (client_uart_seal(g_client_tx, THREE_UART_OUT) != 0 ||
            Transport_Release(TRANSPORT_CLIENT_RX) != 0 ||
            Transport_ClientSend(THREE_UART_OUT, THREE_TIMEOUT_MS) != 0) { return -1; }
        g_two_board_test.phase = BOOT_REPLY;
        return 0;
    }
    if (runtime_input(&runtime, g_client_rx, THREE_UART_IN - 2U, application,
                      sizeof(application), &application_length) != 0 ||
        Transport_Release(TRANSPORT_CLIENT_RX) != 0) { return -1; }
#else
    if (!permit_pending) { return 0; }
    permit_pending = 0U;
    if (p2_client_apply_input(&client, application, sizeof(application), &application_length) != 0) { return -1; }
#endif
    round_started = g_board.systick_ms;
    g_two_board_test.phase = SUFFIX_P1;
    return 0;
}

static int output_link_start(void)
{
#if BOARD_ROLE_P1
    size_t length;
    if (runtime_emit(&runtime, WIRE_OUTPUT, g_client_tx, sizeof(g_client_tx), &length) != 0 ||
        length + 2U != THREE_UART_OUT || client_uart_seal(g_client_tx, THREE_UART_OUT) != 0) { return -1; }
    return Transport_ClientSend(THREE_UART_OUT, THREE_TIMEOUT_MS);
#else
    return p2_client_publish(&client) == 0 ? p2_send() : -1;
#endif
}

static int next_link_round(void)
{
    ++g_two_board_test.row;
    if (g_two_board_test.row == TEST_RECORD_STEPS) {
        if (test_records_finish(&g_test_records) != 0) { return -1; }
        terminal(0U);
        return 0;
    }
    if (prepare_round() != 0 || arm_client_rx(THREE_TIMEOUT_MS) != 0) { return -1; }
    g_two_board_test.phase = PREFIX_P1;
    return 0;
}
#endif

static unsigned direction(unsigned phase)
{
    if (phase == PREFIX_P1 || phase == SUFFIX_P1 || phase == READY_P1) { return 1U; }
    if (phase == PREFIX_P2 || phase == SUFFIX_P2 || phase == TRUNCATE || phase == READY_P2) { return 2U; }
    return 0U;
}

static uint8_t tag_for(unsigned phase)
{
    if (phase <= PREFIX_P2) { return WIRE_PREFIX; }
    if (phase <= SUFFIX_P2) { return WIRE_SUFFIX; }
    if (phase == TRUNCATE) { return WIRE_TRUNCATION; }
    return WIRE_READY;
}

static int begin_frame(void)
{
    unsigned phase = g_two_board_test.phase;
    unsigned role = BOARD_ROLE_P1 ? 1U : 2U;
    unsigned sender = direction(phase);
    size_t length = 0U;
    uint16_t crc;
    memset(g_spi_tx, 0, sizeof(g_spi_tx));
    if (phase == HELLO) {
        g_spi_tx[0] = 0x61U;
        g_spi_tx[1] = (uint8_t)role;
        memcpy(g_spi_tx + 2U, test_run, sizeof(test_run));
        memcpy(g_spi_tx + 18U, g_test_records.bytes + 40U, 64U);
        length = 82U;
#if BOARD_THREE_BOARD_TEST
        memcpy(g_spi_tx + length, compact_binding, sizeof(compact_binding));
        length += sizeof(compact_binding);
#endif
    } else if (phase == SNAPSHOT) {
        unsigned i;
#if BOARD_THREE_BOARD_TEST
        if (runtime.state_version != runtime.step + 1U) { return -1; }
        own[4] = runtime.output;
#else
        if (runtime_emit(&runtime, WIRE_OUTPUT, application, sizeof(application), &application_length) != 0) { return -1; }
        if (load_words(application + WIRE_HEADER_BYTES, own + 4U, 1U) != 0) { return -1; }
#endif
        for (i = 0U; i < 4U; ++i) { own[i] = runtime.state[i]; }
        g_spi_tx[0] = 0x62U;
        {
            uint64_t step = runtime.step;
            for (i = 8U; i != 0U; --i) { g_spi_tx[i] = (uint8_t)step; step >>= 8; }
        }
        for (i = 0U; i < 5U; ++i) { (void)field_to_bytes_be(g_spi_tx + 9U + i * FIELD_BYTES, own + i); }
        length = 89U;
    } else {
        uint8_t tag = tag_for(phase);
        length = tag == WIRE_PREFIX ? 553U : tag == WIRE_SUFFIX ? 41U : tag == WIRE_TRUNCATION ? 73U : 9U;
        if (sender == role) {
            if (phase == TRUNCATE || phase == READY_P1 || phase == READY_P2) {
                if (runtime_emit(&runtime, tag, application, sizeof(application), &application_length) != 0) { return -1; }
            }
            if (application_length != length) { return -1; }
            memcpy(g_spi_tx, application, length);
        }
    }
    crc = wire_crc16_ccitt_false(g_spi_tx, length);
    g_spi_tx[length] = (uint8_t)(crc >> 8);
    g_spi_tx[length + 1U] = (uint8_t)crc;
    return Transport_SPI_Arm((uint16_t)(length + 2U), phase == HELLO ? 30000U : 1000U);
}

static int end_frame(void)
{
    unsigned phase = g_two_board_test.phase;
    unsigned role = BOARD_ROLE_P1 ? 1U : 2U;
    unsigned sender = direction(phase);
    size_t length = g_transport[TRANSPORT_SPI].transferred - 2U;
    uint16_t crc = (uint16_t)(((uint32_t)g_spi_rx[length] << 8) | g_spi_rx[length + 1U]);
    if (crc != wire_crc16_ccitt_false(g_spi_rx, length)) { return -1; }
    if (Transport_Release(TRANSPORT_SPI) != 0) { return -1; }
    ++g_two_board_test.frames;
    if (phase == HELLO) {
        if (g_spi_rx[0] != 0x61U || g_spi_rx[1] != 3U - role ||
            memcmp(g_spi_rx + 2U, test_run, 16U) != 0 ||
            memcmp(g_spi_rx + 18U, g_test_records.bytes + 40U, 64U) != 0) { return -1; }
#if BOARD_THREE_BOARD_TEST
        if (memcmp(g_spi_rx + 82U, compact_binding, sizeof(compact_binding)) != 0) { return -1; }
#endif
        round_started = g_board.systick_ms;
        if (prepare_round() != 0) { return -1; }
    } else if (phase == SNAPSHOT) {
        uint64_t step = 0U;
        uint32_t elapsed;
        unsigned i;
        for (i = 1U; i < 9U; ++i) { step = (step << 8) | g_spi_rx[i]; }
        if (g_spi_rx[0] != 0x62U || step != runtime.step || load_words(g_spi_rx + 9U, peer, 5U) != 0 ||
            test_records_append(&g_test_records, step, own, peer, runtime.state_version == step + 1U) != 0) { return -1; }
        elapsed = g_board.systick_ms - round_started;
        if (elapsed > g_two_board_test.max_round_ms) { g_two_board_test.max_round_ms = elapsed; }
        if (elapsed > 25U) { ++g_two_board_test.overruns; }
#if BOARD_THREE_BOARD_TEST
        g_two_board_test.phase = OUTPUT_LINK;
        return output_link_start();
#else
        if (runtime_sent(&runtime, WIRE_OUTPUT, step) != 0) { return -1; }
        ++g_two_board_test.row;
        if (g_two_board_test.row == TEST_RECORD_STEPS) {
            if (test_records_finish(&g_test_records) != 0) { return -1; }
            terminal(0U);
            return 0;
        }
        next_start = round_started + 25U;
        g_two_board_test.phase = WAIT_PERIOD;
        return 0;
#endif
    } else {
        uint8_t tag = tag_for(phase);
        if (sender == role) {
            if (runtime_sent(&runtime, tag, runtime.step) != 0) { return -1; }
            if (role == 2U && (phase == PREFIX_P2 || phase == SUFFIX_P2) &&
                runtime_peer(&runtime, deferred, length) != 0) { return -1; }
        } else if (role == 2U && (phase == PREFIX_P1 || phase == SUFFIX_P1)) {
            memcpy(deferred, g_spi_rx, length);
        } else if (runtime_peer(&runtime, g_spi_rx, length) != 0) { return -1; }
        if (phase == PREFIX_P2) {
#if BOARD_THREE_BOARD_TEST
#if !BOARD_ROLE_P1
            if (g_two_board_test.row == 0U && arm_client_rx(THREE_BOOT_TIMEOUT_MS) != 0) { return -1; }
#endif
            g_two_board_test.phase = WAIT_INPUT;
            return 0;
#else
            size_t input_length;
            if (role == 1U) {
                if (wire_encode(application, sizeof(application), &input_length, WIRE_CLIENT, WIRE_P1,
                                WIRE_INPUT, runtime.step, words + 49U, 2U) != 0) { return -1; }
            } else {
                FieldElement input[15];
                memcpy(input, words + 49U, 2U * sizeof(FieldElement));
                memcpy(input + 2U, words + 36U, 13U * sizeof(FieldElement));
                if (wire_encode(application, sizeof(application), &input_length, WIRE_CLIENT, WIRE_P2,
                                WIRE_INPUT, runtime.step, input, 15U) != 0) { return -1; }
            }
            if (runtime_input(&runtime, application, input_length, g_spi_tx, sizeof(g_spi_tx), &application_length) != 0) { return -1; }
            memcpy(application, g_spi_tx, application_length);
#endif
        }
    }
    ++g_two_board_test.phase;
    return 0;
}

static void export_poll(void)
{
    if (USART1->SR & USART_SR_RXNE) {
        uint8_t command = (uint8_t)USART1->DR;
        if (command == 'D' && export_index == 0U) { export_index = 1U; }
    }
    if (export_index != 0U && (USART1->SR & USART_SR_TXE)) {
        unsigned index = export_index - 1U;
        uint8_t value;
        if (index < sizeof(export_header)) { value = export_header[index]; }
        else if (index < sizeof(export_header) + TEST_RECORD_IMAGE_BYTES) {
            value = g_test_records.bytes[index - sizeof(export_header)];
        } else { value = index == sizeof(export_header) + TEST_RECORD_IMAGE_BYTES ? (uint8_t)(export_crc >> 8) : (uint8_t)export_crc; }
        USART1->DR = value;
        ++export_index;
        if (index + 1U == sizeof(export_header) + TEST_RECORD_IMAGE_BYTES + 2U) { export_index = 0U; }
    }
}

void TwoBoardTest_Init(void)
{
    FieldElement matrix[34];
    memset((void *)&g_two_board_test, 0, sizeof(g_two_board_test));
    if (load_words(replay_data, matrix, 34U) != 0 ||
        test_records_begin(&g_test_records, BOARD_ROLE_P1 ? 1U : 2U, test_run) != 0 ||
        runtime_init(&runtime, BOARD_ROLE_P1 ? WIRE_P1 : WIRE_P2, UINT64_C(4294967296), matrix, matrix + 30U,
#if BOARD_THREE_BOARD_TEST && !BOARD_ROLE_P1
                     NULL, NULL) != 0) {
#else
                     BOARD_ROLE_P1 ? &pool : NULL, BOARD_ROLE_P1 ? test_binding : NULL) != 0) {
#endif
        terminal(100U); return;
    }
    armed = 0U;
#if BOARD_THREE_BOARD_TEST
    if (three_binding(compact_binding) != 0) { terminal(101U); return; }
#if BOARD_ROLE_P1
    boot_ack = 0U;
    if (arm_client_rx(THREE_BOOT_TIMEOUT_MS) != 0) { terminal(102U); return; }
#else
    permit_pending = 0U;
    if (p2_client_init_compact(&client, &runtime, compact_binding, three_key) != 0) {
        terminal(102U); return;
    }
#endif
#endif
    g_two_board_test.phase = HELLO;
}

void TwoBoardTest_Poll(void)
{
    if (g_two_board_test.phase == TERMINAL) { export_poll(); return; }
    if (g_transport[TRANSPORT_SPI].state == TRANSPORT_FAULT) { terminal(200U + g_transport[TRANSPORT_SPI].error); return; }
#if BOARD_THREE_BOARD_TEST
    if (g_transport[TRANSPORT_CLIENT_RX].state == TRANSPORT_FAULT ||
        g_transport[TRANSPORT_CLIENT_TX].state == TRANSPORT_FAULT) { terminal(220U); return; }
#if !BOARD_ROLE_P1
    {
        int status = service_p2();
        if (status < 0 || (status == 1 &&
            (g_two_board_test.phase != OUTPUT_LINK || next_link_round() != 0))) { terminal(221U); return; }
        if (status == 1) { return; }
    }
#else
    if (g_two_board_test.phase == BOOT_REPLY || g_two_board_test.phase == OUTPUT_LINK) {
        if (g_transport[TRANSPORT_CLIENT_TX].state == TRANSPORT_DONE) {
            if (Transport_Release(TRANSPORT_CLIENT_TX) != 0) { terminal(222U); return; }
            if (g_two_board_test.phase == BOOT_REPLY) {
                boot_ack = 1U;
                if (arm_client_rx(THREE_BOOT_TIMEOUT_MS) != 0) { terminal(223U); return; }
                g_two_board_test.phase = WAIT_INPUT;
            } else if (runtime_sent(&runtime, WIRE_OUTPUT, runtime.step) != 0 ||
                       next_link_round() != 0) { terminal(224U); }
        }
        return;
    }
#endif
    if (g_two_board_test.phase == OUTPUT_LINK) { return; }
    if (g_two_board_test.phase == WAIT_INPUT) {
        if (wait_input() != 0) { terminal(225U); }
        return;
    }
#else
    if (g_two_board_test.phase == WAIT_PERIOD) {
        if (BOARD_ROLE_P1 && (int32_t)(g_board.systick_ms - next_start) < 0) { return; }
        round_started = g_board.systick_ms;
        if (prepare_round() != 0) { terminal(300U); return; }
        g_two_board_test.phase = PREFIX_P1;
    }
#endif
    if (!armed) {
        if (begin_frame() != 0) { terminal(400U + g_two_board_test.phase); return; }
        armed = 1U;
    }
    if (g_transport[TRANSPORT_SPI].state == TRANSPORT_DONE) {
        armed = 0U;
        if (end_frame() != 0) { terminal(500U + g_two_board_test.phase); }
    }
}
#else
void TwoBoardTest_Init(void) { }
void TwoBoardTest_Poll(void) { }
#endif
