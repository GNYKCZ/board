"""Compile the actual transport driver against RAM registers and run event-order scenarios."""
import os
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]
compiler = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))
folder = ROOT / "tests/Build/transport"
folder.mkdir(parents=True, exist_ok=True)
cmsis = (ROOT / "P2/Libraries/CMSIS/stm32f10x.h").read_text()
constants = []
for name, value in re.findall(r"^#define\s+([A-Za-z0-9_]+)\s+\(\(uint(?:8|16|32)_t\)(0x[0-9a-fA-F]+)\)", cmsis, re.M):
    if name.startswith(("USART_", "DMA_CCR1_", "DMA_ISR_", "DMA_IFCR_", "SPI_", "I2C_")):
        constants.append(f"#define {name} {value}U")
header = r'''
#ifndef TRANSPORT_MOCK_BOARD_H
#define TRANSPORT_MOCK_BOARD_H
#include <stddef.h>
#include <stdint.h>
typedef struct { volatile uint32_t CCR, CNDTR, CPAR, CMAR; } DMA_Channel_TypeDef;
typedef struct { volatile uint32_t ISR, IFCR; } DMA_TypeDef;
typedef struct { volatile uint32_t CR1, CR2, SR, DR; } SPI_TypeDef;
typedef struct { volatile uint32_t CR1, CR2, CR3, SR, DR, BRR; } USART_TypeDef;
typedef struct { volatile uint32_t CR1, CR2, SR1, SR2, DR; } I2C_TypeDef;
typedef struct { volatile uint32_t IDR, BSRR, BRR; } GPIO_TypeDef;
typedef struct { volatile uint32_t IMR, RTSR, FTSR, PR; } EXTI_TypeDef;
typedef struct { volatile uint32_t systick_ms; } BoardDiagnostics;
typedef unsigned IRQn_Type;
extern volatile BoardDiagnostics g_board;
extern GPIO_TypeDef gpio_a, gpio_b;
extern DMA_TypeDef dma_one;
extern DMA_Channel_TypeDef dma_channels[8];
extern SPI_TypeDef spi_one;
extern USART_TypeDef usart_one;
extern I2C_TypeDef i2c_one;
extern EXTI_TypeDef exti_one;
extern uint8_t g_spi_rx[1100], g_spi_tx[1100], g_client_rx[124], g_client_tx[80];
#define GPIOA (&gpio_a)
#define GPIOB (&gpio_b)
#define DMA1 (&dma_one)
#define SPI1 (&spi_one)
#define USART1 (&usart_one)
#define I2C1 (&i2c_one)
#define EXTI (&exti_one)
#define GPIO_Pin_0 1U
#define GPIO_Pin_15 32768U
#define EXTI_Line15 32768U
#define EXTI_Line0 1U
#define GPIO_PortSourceGPIOA 0U
#define GPIO_PortSourceGPIOB 1U
#define GPIO_PinSource15 15U
#define GPIO_PinSource0 0U
static inline void NVIC_ClearPendingIRQ(IRQn_Type i) { (void)i; }
static inline void NVIC_EnableIRQ(IRQn_Type i) { (void)i; }
static inline void NVIC_SetPriority(IRQn_Type i, uint32_t p) { (void)i; (void)p; }
static inline void GPIO_EXTILineConfig(unsigned p, unsigned n) { (void)p; (void)n; }
static inline unsigned __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(unsigned mask) { (void)mask; }
'''
for i in range(2, 8):
    header += f"#define DMA1_Channel{i} (&dma_channels[{i}])\n#define DMA1_Channel{i}_IRQn {i}U\n"
for i, name in enumerate(["SPI1", "USART1", "I2C1_EV", "I2C1_ER", "EXTI15_10", "EXTI0"], 10):
    header += f"#define {name}_IRQn {i}U\n"
(folder / "board.h").write_text(header + "\n".join(constants) + "\n#endif\n")
(folder / "stm32f10x_exti.h").write_text("/* EXTI constants are in the mock board header. */\n")
env = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ.get("PATH", ""))
for role, gateway_link in ((1,0),(0,0),(1,1),(0,1)):
    target = folder / f"transport_p{1 if role else 2}_{gateway_link}.exe"
    subprocess.run([str(compiler), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-Wno-pointer-to-int-cast", f"-DBOARD_ROLE_P1={role}",
                    f"-DBOARD_GATEWAY_LINK={gateway_link}", "-I", str(folder),
                    "-I", str(ROOT / "Platform"), str(ROOT / "Platform/board_transport.c"),
                    str(ROOT / "tests/transport_host.c"), "-o", str(target)], check=True, env=env)
    subprocess.run([str(target)], check=True, env=env)
    print(f"P{1 if role else 2}: {'gateway SPI1' if gateway_link else 'legacy'} driver event-order, length and timeout scenarios passed")

(folder / "stm32f10x.h").write_text(r'''
#include "board.h"
typedef struct { uint32_t MAPR; } AFIO_TypeDef;
extern AFIO_TypeDef afio;
#define AFIO (&afio)
#define AFIO_MAPR_USART2_REMAP (1U << 3)
#define USART2 (&usart_one)
#define USART2_IRQn 38U
#define ENABLE 1U
#define GPIO_Pin_2 4U
#define GPIO_Pin_3 8U
#define GPIO_Speed_10MHz 1U
#define GPIO_Mode_AF_PP 2U
#define GPIO_Mode_IPU 3U
#define RCC_APB2Periph_GPIOA 4U
#define RCC_APB2Periph_AFIO 1U
#define RCC_APB1Periph_USART2 (1U << 17)
#define RCC_AHBPeriph_DMA1 1U
#define USART_FLAG_TC USART_SR_TC
typedef struct { uint32_t PCLK1_Frequency; } RCC_ClocksTypeDef;
typedef struct { uint16_t GPIO_Pin; unsigned GPIO_Mode, GPIO_Speed; } GPIO_InitTypeDef;
typedef struct { unsigned USART_BaudRate; } USART_InitTypeDef;
static inline void RCC_GetClocksFreq(RCC_ClocksTypeDef *c) { c->PCLK1_Frequency = 36000000U; }
static inline void RCC_APB2PeriphClockCmd(unsigned a, unsigned b) { (void)a; (void)b; }
static inline void RCC_APB1PeriphClockCmd(unsigned a, unsigned b) { (void)a; (void)b; }
static inline void RCC_AHBPeriphClockCmd(unsigned a, unsigned b) { (void)a; (void)b; }
static inline void GPIO_StructInit(GPIO_InitTypeDef *pin) { (void)pin; }
static inline void GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *pin) { (void)port; (void)pin; }
static inline void USART_DeInit(USART_TypeDef *p) { *p = (USART_TypeDef){0}; }
static inline void USART_StructInit(USART_InitTypeDef *p) { (void)p; }
static inline void USART_Init(USART_TypeDef *p, USART_InitTypeDef *c) {
    p->BRR = 36000000U / c->USART_BaudRate;
}
static inline void USART_ClearFlag(USART_TypeDef *p, unsigned flag) { p->SR &= ~flag; }
''')
gateway = ROOT / "Platform/Gateway"
target = folder / "gateway_uart2.exe"
subprocess.run([str(compiler), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
                "-I", str(folder), "-I", str(gateway), str(gateway / "gateway_uart2.c"),
                str(ROOT / "tests/gateway_uart2_host.c"), "-o", str(target)], check=True, env=env)
subprocess.run([str(target)], check=True, env=env)
