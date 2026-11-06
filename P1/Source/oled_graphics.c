/*
 * Character bitmaps adapted from WHEELTEC HARDWARE/OLED/oledfont.h.
 * WHEELTEC / minibalance, wheeltec.net, shop114407458.taobao.com.
 * Original reference driver: Version 1.0, updated 2021-12-09, All rights reserved.
 * Only the P, 1, 2 glyphs needed by this boot screen are included.
 */
#include "oled_graphics.h"

static const uint8_t glyph_p[16] = {
    0x10,0x04,0x1F,0xFC,0x10,0x84,0x10,0x80,
    0x10,0x80,0x10,0x80,0x0F,0x00,0x00,0x00
};
static const uint8_t glyph_1[16] = {
    0x00,0x00,0x08,0x04,0x08,0x04,0x1F,0xFC,
    0x00,0x04,0x00,0x04,0x00,0x00,0x00,0x00
};
static const uint8_t glyph_2[16] = {
    0x00,0x00,0x0E,0x0C,0x10,0x14,0x10,0x24,
    0x10,0x44,0x11,0x84,0x0E,0x0C,0x00,0x00
};

static void draw_glyph(uint8_t frame[OLED_PAGES][OLED_WIDTH],
                       uint8_t x, const uint8_t *glyph)
{
    uint32_t col, row, dx, dy;
    /* 8x16 reference font scaled 2x to 16x32; text box centred at (48,16). */
    for (col = 0U; col < 8U; ++col) {
        for (row = 0U; row < 16U; ++row) {
            if ((glyph[col * 2U + row / 8U] & (0x80U >> (row % 8U))) == 0U) {
                continue;
            }
            for (dx = 0U; dx < 2U; ++dx) {
                for (dy = 0U; dy < 2U; ++dy) {
                    uint32_t px = x + col * 2U + dx;
                    uint32_t py = 16U + row * 2U + dy;
                    frame[7U - py / 8U][px] |= (uint8_t)(1U << (7U - py % 8U));
                }
            }
        }
    }
}

void OLED_RenderRole(uint8_t role, uint8_t frame[OLED_PAGES][OLED_WIDTH])
{
    uint32_t page, col;
    for (page = 0U; page < OLED_PAGES; ++page) {
        for (col = 0U; col < OLED_WIDTH; ++col) {
            frame[page][col] = 0U;
        }
    }
    if (role != 1U && role != 2U) {
        return;
    }
    draw_glyph(frame, 48U, glyph_p);
    draw_glyph(frame, 64U, role == 1U ? glyph_1 : glyph_2);
}

/* Compact 5x7 diagnostic glyphs, authored for the test status line. */
void OLED_RenderTestStatus(unsigned status, unsigned failure,
                           uint8_t frame[OLED_PAGES][OLED_WIDTH])
{
    static const uint8_t glyphs[][5] = {
        {0x7f,0x09,0x09,0x09,0x06}, /* P */
        {0x7e,0x09,0x09,0x09,0x7e}, /* A */
        {0x26,0x49,0x49,0x49,0x32}, /* S */
        {0x7f,0x09,0x09,0x09,0x01}, /* F */
        {0x00,0x41,0x7f,0x41,0x00}, /* I */
        {0x7f,0x40,0x40,0x40,0x40}, /* L */
        {0x7f,0x41,0x41,0x22,0x1c}, /* D */
        {0x3e,0x41,0x41,0x41,0x3e}, /* O */
        {0x7f,0x02,0x04,0x08,0x7f}, /* N */
        {0x7f,0x49,0x49,0x49,0x41}, /* E */
        {0x3e,0x51,0x49,0x45,0x3e}, /* 0 */
        {0x00,0x42,0x7f,0x40,0x00}, /* 1 */
        {0x42,0x61,0x51,0x49,0x46}, /* 2 */
        {0x21,0x41,0x45,0x4b,0x31}, /* 3 */
        {0x18,0x14,0x12,0x7f,0x10}, /* 4 */
        {0x27,0x45,0x45,0x45,0x39}, /* 5 */
        {0x3c,0x4a,0x49,0x49,0x30}, /* 6 */
        {0x01,0x71,0x09,0x05,0x03}, /* 7 */
        {0x36,0x49,0x49,0x49,0x36}, /* 8 */
        {0x06,0x49,0x49,0x29,0x1e}  /* 9 */
    };
    static const uint8_t extra[][5] = {
        {0x01,0x01,0x7f,0x01,0x01}, /* T */
        {0x3f,0x40,0x38,0x40,0x3f}, /* W */
        {0x7f,0x09,0x19,0x29,0x46}, /* R */
        {0x3f,0x40,0x40,0x40,0x3f}  /* U */
    };
    static const uint8_t progress[][4] = {{4,8,4,20},{21,1,4,20},{22,23,8,255}};
    static const uint8_t words[][4] = {{6,7,8,9},{0,1,2,2},{3,1,4,5}};
    const uint8_t *word;
    unsigned ch, x, y, px, py, glyph;
    unsigned width = 4U, left = 40U, divisor = 100U;
    if (status > 5U) { return; }
    word = status < 2U ? progress[status] : status == 5U ? progress[2] : words[status - 2U];
    if (((status == 4U && failure != 0U) || status == 1U || status == 5U) && failure <= 999U) {
        width = 8U;
        left = 16U;
    }
    for (x = 0U; x < OLED_WIDTH; ++x) { frame[0][x] = 0U; frame[1][x] = 0U; }
    for (ch = 0U; ch < width; ++ch) {
        if (ch == 4U) { continue; } /* Space between FAIL and the code. */
        if (ch < 4U) { glyph = word[ch]; }
        else {
            glyph = 10U + (failure / divisor) % 10U;
            divisor /= 10U;
        }
        if (glyph == 255U) { continue; }
        for (x = 0U; x < 5U; ++x) {
            for (y = 0U; y < 7U; ++y) {
                if ((((glyph < 20U ? glyphs[glyph][x] : extra[glyph-20U][x])) & (1U << y)) == 0U) { continue; }
                px = left + ch * 12U + x * 2U;
                py = 48U + y * 2U;
                frame[7U - py / 8U][px] |= (uint8_t)(1U << (7U - py % 8U));
                frame[7U - py / 8U][px + 1U] |= (uint8_t)(1U << (7U - py % 8U));
            }
        }
    }
}
