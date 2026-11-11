"""Compile actual G SPI2/USART2 drivers against register models."""
import os
from pathlib import Path
import re
import subprocess

BOARD = Path(__file__).resolve().parents[1]
GATEWAY = BOARD / "Gateway"
OUT = BOARD / "tests/Build/Gateway/io"


def check():
    OUT.mkdir(parents=True, exist_ok=True)
    cmsis = (GATEWAY / "CORE/stm32f10x.h").read_text()
    constants = []
    for name, value in re.findall(r"^#define\s+([A-Za-z0-9_]+)\s+\(\(uint(?:8|16|32)_t\)(0x[0-9a-fA-F]+)\)", cmsis, re.M):
        if name.startswith(("SPI_", "DMA_CCR1_", "DMA_ISR_", "DMA_IFCR_", "USART_")):
            constants.append(f"#define {name} {value}U")
    header = r"""
#ifndef G_IO_MOCK_H
#define G_IO_MOCK_H
#include <stdint.h>
#include <stddef.h>
typedef struct { uint32_t IDR, BSRR, BRR; } GPIO_TypeDef;
typedef struct { uint32_t CR1, CR2, SR, DR; } SPI_TypeDef;
typedef struct { uint32_t CR1, CR2, CR3, SR, DR, BRR; } USART_TypeDef;
typedef struct { uint32_t ISR, IFCR; } DMA_TypeDef;
typedef struct { uint32_t CCR, CNDTR, CPAR, CMAR; } DMA_Channel_TypeDef;
typedef struct { uint32_t IMR, FTSR, RTSR, PR; } EXTI_TypeDef;
typedef struct { uint32_t MAPR; } AFIO_TypeDef;
typedef unsigned IRQn_Type;
extern GPIO_TypeDef gpio_a, gpio_b;
extern SPI_TypeDef spi2;
extern USART_TypeDef uart2;
extern DMA_TypeDef dma1;
extern DMA_Channel_TypeDef channels[8];
extern EXTI_TypeDef exti;
extern AFIO_TypeDef afio;
#define GPIOA (&gpio_a)
#define GPIOB (&gpio_b)
#define SPI2 (&spi2)
#define USART2 (&uart2)
#define DMA1 (&dma1)
#define EXTI (&exti)
#define AFIO (&afio)
#define AFIO_MAPR_USART2_REMAP 8U
#define ENABLE 1U
#define GPIO_Pin_0 1U
#define GPIO_Pin_2 4U
#define GPIO_Pin_3 8U
#define GPIO_Pin_8 256U
#define GPIO_Pin_12 4096U
#define GPIO_Pin_13 8192U
#define GPIO_Pin_14 16384U
#define GPIO_Pin_15 32768U
#define GPIO_Mode_Out_PP 1U
#define GPIO_Mode_AF_PP 2U
#define GPIO_Mode_IN_FLOATING 3U
#define GPIO_Mode_IPD 4U
#define GPIO_Mode_IPU 5U
#define GPIO_Speed_10MHz 1U
#define SPI_Mode_Master 0x104U
#define SPI_NSS_Soft 0x200U
#define SPI_BaudRatePrescaler_16 0x18U
#define SPI_NSSInternalSoft_Set 0x100U
#define EXTI_Line0 1U
#define EXTI_Line8 256U
#define GPIO_PortSourceGPIOA 0U
#define GPIO_PinSource0 0U
#define GPIO_PinSource8 8U
#define RCC_APB2Periph_GPIOA 1U
#define RCC_APB2Periph_GPIOB 2U
#define RCC_APB2Periph_AFIO 4U
#define RCC_APB1Periph_SPI2 1U
#define RCC_APB1Periph_USART2 2U
#define RCC_AHBPeriph_DMA1 1U
#define SPI2_IRQn 10U
#define EXTI0_IRQn 11U
#define EXTI9_5_IRQn 23U
#define USART2_IRQn 12U
#define USART_FLAG_TC USART_SR_TC
typedef struct { unsigned GPIO_Pin, GPIO_Mode, GPIO_Speed; } GPIO_InitTypeDef;
typedef struct { unsigned SPI_Mode, SPI_NSS, SPI_BaudRatePrescaler; } SPI_InitTypeDef;
typedef struct { unsigned USART_BaudRate; } USART_InitTypeDef;
typedef struct { unsigned PCLK1_Frequency; } RCC_ClocksTypeDef;
static inline unsigned __get_PRIMASK(void) { return 0U; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(unsigned x) { (void)x; }
static inline void RCC_GetClocksFreq(RCC_ClocksTypeDef *c) { c->PCLK1_Frequency = 36000000U; }
static inline void RCC_APB2PeriphClockCmd(unsigned a, unsigned b) { (void)a; (void)b; }
static inline void RCC_APB1PeriphClockCmd(unsigned a, unsigned b) { (void)a; (void)b; }
static inline void RCC_AHBPeriphClockCmd(unsigned a, unsigned b) { (void)a; (void)b; }
static inline void GPIO_StructInit(GPIO_InitTypeDef *p) { (void)p; }
static inline void GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *c) { (void)p; (void)c; }
static inline void GPIO_EXTILineConfig(unsigned a, unsigned b) { (void)a; (void)b; }
static inline void SPI_I2S_DeInit(SPI_TypeDef *p) { *p = (SPI_TypeDef){0}; }
static inline void SPI_StructInit(SPI_InitTypeDef *p) { (void)p; }
static inline void SPI_Init(SPI_TypeDef *p, SPI_InitTypeDef *c) {
    p->CR1 = c->SPI_Mode | c->SPI_NSS | c->SPI_BaudRatePrescaler;
}
static inline void SPI_NSSInternalSoftwareConfig(SPI_TypeDef *p, unsigned v) { p->CR1 |= v; }
static inline void USART_DeInit(USART_TypeDef *p) { *p = (USART_TypeDef){0}; }
static inline void USART_StructInit(USART_InitTypeDef *p) { (void)p; }
static inline void USART_Init(USART_TypeDef *p, USART_InitTypeDef *c) { p->BRR = 36000000U/c->USART_BaudRate; }
static inline void USART_ClearFlag(USART_TypeDef *p, unsigned v) { p->SR &= ~v; }
static inline void NVIC_ClearPendingIRQ(unsigned x) { (void)x; }
static inline void NVIC_SetPriority(unsigned x, unsigned y) { (void)x; (void)y; }
static inline void NVIC_EnableIRQ(unsigned x) { (void)x; }
"""
    for number in (4, 5, 6, 7):
        header += f"#define DMA1_Channel{number} (&channels[{number}])\n"
        header += f"#define DMA1_Channel{number}_IRQn {number}U\n"
    (OUT / "stm32f10x.h").write_text(header + "\n".join(constants) + "\n#endif\n")
    compiler = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))
    env = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ.get("PATH", ""))
    paths = [OUT, GATEWAY / "CONFIG", GATEWAY / "HARDWARE/SPI2_P2",
             GATEWAY / "HARDWARE/USART2_P1", GATEWAY / "HARDWARE/TIME", GATEWAY / "PROTOCOL", BOARD / "Common"]
    for number in (8,0):
        variant=OUT/f"ready{number}"
        variant.mkdir(exist_ok=True)
        config=(GATEWAY/"CONFIG/gateway_config.h").read_text()
        config=re.sub(r"(^#define\s+GW_P2_READY_PIN_NUMBER\s+)\d+U",rf"\g<1>{number}U",config,flags=re.M)
        (variant/"gateway_config.h").write_text(config)
        output=variant/"io.exe"
        subprocess.run([str(compiler), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
            *[arg for p in [variant,*paths] for arg in ("-I", str(p))],
            str(GATEWAY / "HARDWARE/SPI2_P2/spi2_p2.c"), str(GATEWAY / "HARDWARE/USART2_P1/usart2_p1.c"),
            str(BOARD / "tests/gateway_io_host.c"), "-o", str(output)], check=True, env=env)
        subprocess.run([str(output)], check=True, env=env)
        print(f"G READY PA{number}: selected GPIO/EXTI configuration passed")


if __name__ == "__main__":
    check()
