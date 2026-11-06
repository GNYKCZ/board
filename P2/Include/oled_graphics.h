#ifndef OLED_GRAPHICS_H
#define OLED_GRAPHICS_H
#include <stdint.h>

#define OLED_WIDTH 128U
#define OLED_PAGES 8U
/* Uses the reference driver's C0 COM scan and vertically reversed page mapping. */
void OLED_RenderRole(uint8_t role, uint8_t frame[OLED_PAGES][OLED_WIDTH]);
void OLED_RenderTestStatus(unsigned status, unsigned failure,
                           uint8_t frame[OLED_PAGES][OLED_WIDTH]);
#endif
