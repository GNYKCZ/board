/*
 * Six-pin, write-only SPI OLED. Command sequence and page addressing adapted
 * from WHEELTEC HARDWARE/OLED/oled.c, Version 1.0 (2021-12-09).
 * WHEELTEC, wheeltec.net, shop114407458.taobao.com, All rights reserved.
 * GPIOs deliberately differ from the reference: SPI1 belongs to the peer link.
 */
#include "oled.h"

uint8_t g_oled_frame[OLED_PAGES][OLED_WIDTH];

static void edge_delay(void)
{
    volatile uint32_t cycles = 8U;
    while (cycles != 0U) {
        --cycles;
        __NOP();
    }
}

static void delay_ms(uint32_t milliseconds)
{
    uint32_t start = g_board.systick_ms;
    while ((uint32_t)(g_board.systick_ms - start) < milliseconds) {
        __WFI();
    }
}

static void write_byte(uint8_t value, uint8_t is_data)
{
    uint32_t bit;
    GPIO_WriteBit(BOARD_OLED_DC_PORT, BOARD_OLED_DC_PIN,
                  is_data != 0U ? Bit_SET : Bit_RESET);
    edge_delay();
    for (bit = 0U; bit < 8U; ++bit) {
        GPIO_ResetBits(BOARD_OLED_CLOCK_PORT, BOARD_OLED_CLOCK_PIN);
        GPIO_WriteBit(BOARD_OLED_DATA_PORT, BOARD_OLED_DATA_PIN,
                      (value & 0x80U) != 0U ? Bit_SET : Bit_RESET);
        edge_delay();
        GPIO_SetBits(BOARD_OLED_CLOCK_PORT, BOARD_OLED_CLOCK_PIN);
        edge_delay();
        value = (uint8_t)(value << 1);
    }
    GPIO_ResetBits(BOARD_OLED_CLOCK_PORT, BOARD_OLED_CLOCK_PIN);
    edge_delay();
}

void OLED_ShowBootRole(void)
{
    uint32_t i, page, col;
    /* Reference parameters, including D5=80 decimal (0x50) and C0 scan. */
    static const uint8_t commands[] = {
        0xAE, 0xD5, 0x50, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC0, 0xDA, 0x12,
        0x81, 0xEF, 0xD9, 0xF1, 0xDB, 0x30, 0xA4, 0xA6
    };
    if (g_board.initialized == 0U && (g_board.errors == 0U ||
        (g_board.errors & (BOARD_ERROR_CLOCK|BOARD_ERROR_GPIO|BOARD_ERROR_OLED|BOARD_ERROR_SYSTICK)))) {
        return;
    }
    g_board.oled_status = OLED_STATUS_NOT_RUN;
    /* Stabilise power, issue the same 100 ms hardware reset as the reference. */
    delay_ms(100U);
    GPIO_ResetBits(BOARD_OLED_RESET_PORT, BOARD_OLED_RESET_PIN);
    delay_ms(100U);
    GPIO_SetBits(BOARD_OLED_RESET_PORT, BOARD_OLED_RESET_PIN);
    delay_ms(10U);
    for (i = 0U; i < sizeof(commands); ++i) {
        write_byte(commands[i], 0U);
    }
#if BOARD_ROLE_P1
    OLED_RenderRole(1U, g_oled_frame);
#else
    OLED_RenderRole(2U, g_oled_frame);
#endif
    /* Fill every page before DISPLAY ON, so power-on RAM garbage stays hidden. */
    for (page = 0U; page < OLED_PAGES; ++page) {
        write_byte((uint8_t)(0xB0U + page), 0U);
        write_byte(0x00U, 0U);
        write_byte(0x10U, 0U);
        for (col = 0U; col < OLED_WIDTH; ++col) {
            write_byte(g_oled_frame[page][col], 1U);
        }
    }
    write_byte(0xAFU, 0U);
    GPIO_SetBits(BOARD_OLED_DC_PORT, BOARD_OLED_DC_PIN);
    g_board.oled_status = OLED_STATUS_WRITTEN;
}

void OLED_ShowTestStatus(unsigned status, unsigned failure)
{
    unsigned page, col;
    if (!g_board.initialized || status < 2U || status > 4U) { return; }
    OLED_RenderTestStatus(status, failure, g_oled_frame);
    for (page = 0U; page < 2U; ++page) {
        write_byte((uint8_t)(0xB0U + page), 0U);
        write_byte(0x00U, 0U);
        write_byte(0x10U, 0U);
        for (col = 0U; col < OLED_WIDTH; ++col) { write_byte(g_oled_frame[page][col], 1U); }
    }
}

/* Main-loop only. Latest status coalesces; at most one OLED byte per 2 ms. */
static unsigned wanted_status=~0U, wanted_code, shown_status=~0U, shown_code;
static unsigned writing_status, writing_code, status_position;
static uint32_t status_tick;
void OLED_RequestStatus(unsigned status,unsigned code)
{
    if (status>5U) { return; }
    if (wanted_status==status && wanted_code==code) { return; }
    if (status==4U && wanted_status!=4U) { status_position=0U; }
    wanted_status=status; wanted_code=code;
}
void OLED_StatusPoll(void)
{
    unsigned offset,page;
    if (g_board.oled_status!=OLED_STATUS_WRITTEN || wanted_status>5U ||
        (uint32_t)(g_board.systick_ms-status_tick)<2U) { return; }
    if (!status_position) {
        if (shown_status==wanted_status && shown_code==wanted_code) { return; }
        writing_status=wanted_status; writing_code=wanted_code;
        OLED_RenderTestStatus(writing_status,writing_code,g_oled_frame);
    }
    status_tick=g_board.systick_ms;
    page=status_position/131U; offset=status_position%131U;
    if (offset<3U) { write_byte(offset==0U?(uint8_t)(0xB0U+page):offset==1U?0U:0x10U,0U); }
    else { write_byte(g_oled_frame[page][offset-3U],1U); }
    if (++status_position==262U) {
        status_position=0U; shown_status=writing_status; shown_code=writing_code;
    }
}
