/* Host-only GPIO/tick model. Never add this directory to a firmware project. */
#ifndef STM32F10X_H
#define STM32F10X_H
#include <stdint.h>
typedef struct { uint32_t ODR; } GPIO_TypeDef;
extern GPIO_TypeDef test_gpio_a, test_gpio_b;
#define GPIOA (&test_gpio_a)
#define GPIOB (&test_gpio_b)
#define GPIO_Pin_0 ((uint16_t)0x0001)
#define GPIO_Pin_1 ((uint16_t)0x0002)
#define GPIO_Pin_8 ((uint16_t)0x0100)
#define GPIO_Pin_9 ((uint16_t)0x0200)
typedef enum { Bit_RESET = 0, Bit_SET = 1 } BitAction;
void GPIO_SetBits(GPIO_TypeDef *port, uint16_t pins);
void GPIO_ResetBits(GPIO_TypeDef *port, uint16_t pins);
void GPIO_WriteBit(GPIO_TypeDef *port, uint16_t pin, BitAction bit);
void test_wfi(void);
#define __WFI() test_wfi()
#define __NOP() ((void)0)
#endif
