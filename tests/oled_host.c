/* Runs the actual firmware OLED driver against captured GPIO edges. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "oled.h"

GPIO_TypeDef test_gpio_a, test_gpio_b;
volatile BoardDiagnostics g_board;
static unsigned count, bits, byte, resets;
static uint8_t stream[1200], dc_stream[1200];

static void update(GPIO_TypeDef *port, uint16_t pins, unsigned high)
{
    uint32_t before = port->ODR;
    uint32_t allowed = port == GPIOA ? (GPIO_Pin_0 | GPIO_Pin_1) :
                                      (GPIO_Pin_8 | GPIO_Pin_9);
    assert(port == GPIOA || port == GPIOB);
    assert((pins & ~allowed) == 0U); /* No OLED write may touch the peer link. */
    if (high) { port->ODR |= pins; } else { port->ODR &= ~pins; }
    if (port == GPIOA && (pins & GPIO_Pin_0) && !high) { ++resets; }
    if (port == GPIOB && !(before & GPIO_Pin_8) && (port->ODR & GPIO_Pin_8)) {
        byte = (byte << 1) | ((port->ODR & GPIO_Pin_9) != 0);
        ++bits;
        if (bits == 8U) {
            assert(count < sizeof(stream));
            stream[count] = (uint8_t)byte;
            dc_stream[count] = (GPIOA->ODR & GPIO_Pin_1) != 0;
            ++count; bits = byte = 0U;
        }
    }
}

void GPIO_SetBits(GPIO_TypeDef *port, uint16_t pins) { update(port, pins, 1U); }
void GPIO_ResetBits(GPIO_TypeDef *port, uint16_t pins) { update(port, pins, 0U); }
void GPIO_WriteBit(GPIO_TypeDef *port, uint16_t pin, BitAction bit) { update(port, pin, bit); }
void test_wfi(void) { ++g_board.systick_ms; }

static void save(const char *filename, const void *data, size_t length)
{
    FILE *file = fopen(filename, "wb");
    assert(file != NULL);
    assert(fwrite(data, 1, length, file) == length);
    assert(fclose(file) == 0);
}

int main(void)
{
    uint8_t guard[1026];
    memset(guard, 0xA5, sizeof(guard));
    OLED_RenderRole(0U, (uint8_t (*)[128])&guard[1]);
    assert(guard[0] == 0xA5 && guard[1025] == 0xA5);
    for (unsigned i = 1U; i <= 1024U; ++i) { assert(guard[i] == 0U); }
    /* Initialization failure must suppress all display output. */
    OLED_ShowBootRole();
    assert(count == 0U && resets == 0U);
    g_board.initialized = 1U;
    GPIOA->ODR = GPIO_Pin_0 | GPIO_Pin_1;
    OLED_ShowBootRole();
    assert(bits == 0U && count == 1073U && resets == 1U);
    assert(g_board.systick_ms >= 210U && g_board.oled_status == OLED_STATUS_WRITTEN);
    assert((GPIOB->ODR & GPIO_Pin_8) == 0U && (GPIOA->ODR & GPIO_Pin_0) != 0U);
    save("frame.bin", g_oled_frame, sizeof(g_oled_frame));
    save("stream.bin", stream, count);
    save("dc.bin", dc_stream, count);
    {
        uint8_t role_pixels[768], last_status[256];
        unsigned status;
        memcpy(role_pixels, &g_oled_frame[2][0], sizeof(role_pixels));
        memset(last_status, 0, sizeof(last_status));
        count = 0U;
        OLED_ShowTestStatus(1U, 0U);
        assert(count == 0U); /* RUNNING never renders a terminal result. */
        for (status = 2U; status <= 4U; ++status) {
            count = 0U;
            OLED_ShowTestStatus(status, 0U);
            assert(count == 262U && resets == 1U);
            assert(memcmp(role_pixels, &g_oled_frame[2][0], sizeof(role_pixels)) == 0);
            assert(memcmp(last_status, g_oled_frame, sizeof(last_status)) != 0);
            memcpy(last_status, g_oled_frame, sizeof(last_status));
        }
        count = 0U;
        OLED_ShowTestStatus(4U, 204U);
        assert(count == 262U && resets == 1U);
        assert(memcmp(role_pixels, &g_oled_frame[2][0], sizeof(role_pixels)) == 0);
        assert(memcmp(last_status, g_oled_frame, sizeof(last_status)) != 0);
        memcpy(last_status, g_oled_frame, sizeof(last_status));
        count = 0U;
        OLED_ShowTestStatus(4U, 205U);
        assert(count == 262U);
        for (unsigned page = 0U; page < 2U; ++page) {
            assert(memcmp(last_status + page * 128U, g_oled_frame[page], 100U) == 0);
        }
        assert(memcmp(last_status, g_oled_frame, sizeof(last_status)) != 0);
        g_board.initialized = 0U;
        count = 0U;
        OLED_ShowTestStatus(3U, 0U);
        assert(count == 0U);
    }
    /* Bounded live updates never issue more than one byte in the same tick. */
    count=0U; g_board.initialized=1U;
    OLED_RequestStatus(1U,4U);
    for (unsigned i=0U;i<600U;++i) {
        unsigned before=count;
        OLED_StatusPoll(); OLED_StatusPoll();
        assert(count-before<=1U);
        ++g_board.systick_ms;
    }
    assert(count==262U);
    OLED_RequestStatus(5U,7U);
    for (unsigned i=0U;i<600U;++i) { OLED_StatusPoll(); ++g_board.systick_ms; }
    assert(count==524U);
    g_board.initialized=0U; OLED_RequestStatus(4U,908U);
    for (unsigned i=0U;i<600U;++i) { OLED_StatusPoll(); ++g_board.systick_ms; }
    assert(count==786U); /* Safe initialized panel still reports a later self-test failure. */
    return 0;
}
