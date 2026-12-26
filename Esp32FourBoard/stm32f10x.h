#ifndef ESP32_FOURBOARD_STM32F10X_STUB_H
#define ESP32_FOURBOARD_STM32F10X_STUB_H
#include <stdint.h>
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t  u8;
typedef struct { uint16_t DR2, DR3; } FcBkp;
extern FcBkp fc_bkp;
#define BKP (&fc_bkp)
#endif
