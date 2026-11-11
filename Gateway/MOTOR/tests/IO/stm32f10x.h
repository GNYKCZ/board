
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
#define DMA1_Channel4 (&channels[4])
#define DMA1_Channel4_IRQn 4U
#define DMA1_Channel5 (&channels[5])
#define DMA1_Channel5_IRQn 5U
#define DMA1_Channel6 (&channels[6])
#define DMA1_Channel6_IRQn 6U
#define DMA1_Channel7 (&channels[7])
#define DMA1_Channel7_IRQn 7U
#define DMA_ISR_GIF1 0x00000001U
#define DMA_ISR_TCIF1 0x00000002U
#define DMA_ISR_HTIF1 0x00000004U
#define DMA_ISR_TEIF1 0x00000008U
#define DMA_ISR_GIF2 0x00000010U
#define DMA_ISR_TCIF2 0x00000020U
#define DMA_ISR_HTIF2 0x00000040U
#define DMA_ISR_TEIF2 0x00000080U
#define DMA_ISR_GIF3 0x00000100U
#define DMA_ISR_TCIF3 0x00000200U
#define DMA_ISR_HTIF3 0x00000400U
#define DMA_ISR_TEIF3 0x00000800U
#define DMA_ISR_GIF4 0x00001000U
#define DMA_ISR_TCIF4 0x00002000U
#define DMA_ISR_HTIF4 0x00004000U
#define DMA_ISR_TEIF4 0x00008000U
#define DMA_ISR_GIF5 0x00010000U
#define DMA_ISR_TCIF5 0x00020000U
#define DMA_ISR_HTIF5 0x00040000U
#define DMA_ISR_TEIF5 0x00080000U
#define DMA_ISR_GIF6 0x00100000U
#define DMA_ISR_TCIF6 0x00200000U
#define DMA_ISR_HTIF6 0x00400000U
#define DMA_ISR_TEIF6 0x00800000U
#define DMA_ISR_GIF7 0x01000000U
#define DMA_ISR_TCIF7 0x02000000U
#define DMA_ISR_HTIF7 0x04000000U
#define DMA_ISR_TEIF7 0x08000000U
#define DMA_IFCR_CGIF1 0x00000001U
#define DMA_IFCR_CTCIF1 0x00000002U
#define DMA_IFCR_CHTIF1 0x00000004U
#define DMA_IFCR_CTEIF1 0x00000008U
#define DMA_IFCR_CGIF2 0x00000010U
#define DMA_IFCR_CTCIF2 0x00000020U
#define DMA_IFCR_CHTIF2 0x00000040U
#define DMA_IFCR_CTEIF2 0x00000080U
#define DMA_IFCR_CGIF3 0x00000100U
#define DMA_IFCR_CTCIF3 0x00000200U
#define DMA_IFCR_CHTIF3 0x00000400U
#define DMA_IFCR_CTEIF3 0x00000800U
#define DMA_IFCR_CGIF4 0x00001000U
#define DMA_IFCR_CTCIF4 0x00002000U
#define DMA_IFCR_CHTIF4 0x00004000U
#define DMA_IFCR_CTEIF4 0x00008000U
#define DMA_IFCR_CGIF5 0x00010000U
#define DMA_IFCR_CTCIF5 0x00020000U
#define DMA_IFCR_CHTIF5 0x00040000U
#define DMA_IFCR_CTEIF5 0x00080000U
#define DMA_IFCR_CGIF6 0x00100000U
#define DMA_IFCR_CTCIF6 0x00200000U
#define DMA_IFCR_CHTIF6 0x00400000U
#define DMA_IFCR_CTEIF6 0x00800000U
#define DMA_IFCR_CGIF7 0x01000000U
#define DMA_IFCR_CTCIF7 0x02000000U
#define DMA_IFCR_CHTIF7 0x04000000U
#define DMA_IFCR_CTEIF7 0x08000000U
#define DMA_CCR1_EN 0x0001U
#define DMA_CCR1_TCIE 0x0002U
#define DMA_CCR1_HTIE 0x0004U
#define DMA_CCR1_TEIE 0x0008U
#define DMA_CCR1_DIR 0x0010U
#define DMA_CCR1_CIRC 0x0020U
#define DMA_CCR1_PINC 0x0040U
#define DMA_CCR1_MINC 0x0080U
#define DMA_CCR1_PSIZE 0x0300U
#define DMA_CCR1_PSIZE_0 0x0100U
#define DMA_CCR1_PSIZE_1 0x0200U
#define DMA_CCR1_MSIZE 0x0C00U
#define DMA_CCR1_MSIZE_0 0x0400U
#define DMA_CCR1_MSIZE_1 0x0800U
#define DMA_CCR1_PL 0x3000U
#define DMA_CCR1_PL_0 0x1000U
#define DMA_CCR1_PL_1 0x2000U
#define DMA_CCR1_MEM2MEM 0x4000U
#define SPI_CR1_CPHA 0x0001U
#define SPI_CR1_CPOL 0x0002U
#define SPI_CR1_MSTR 0x0004U
#define SPI_CR1_BR 0x0038U
#define SPI_CR1_BR_0 0x0008U
#define SPI_CR1_BR_1 0x0010U
#define SPI_CR1_BR_2 0x0020U
#define SPI_CR1_SPE 0x0040U
#define SPI_CR1_LSBFIRST 0x0080U
#define SPI_CR1_SSI 0x0100U
#define SPI_CR1_SSM 0x0200U
#define SPI_CR1_RXONLY 0x0400U
#define SPI_CR1_DFF 0x0800U
#define SPI_CR1_CRCNEXT 0x1000U
#define SPI_CR1_CRCEN 0x2000U
#define SPI_CR1_BIDIOE 0x4000U
#define SPI_CR1_BIDIMODE 0x8000U
#define SPI_CR2_RXDMAEN 0x01U
#define SPI_CR2_TXDMAEN 0x02U
#define SPI_CR2_SSOE 0x04U
#define SPI_CR2_ERRIE 0x20U
#define SPI_CR2_RXNEIE 0x40U
#define SPI_CR2_TXEIE 0x80U
#define SPI_SR_RXNE 0x01U
#define SPI_SR_TXE 0x02U
#define SPI_SR_CHSIDE 0x04U
#define SPI_SR_UDR 0x08U
#define SPI_SR_CRCERR 0x10U
#define SPI_SR_MODF 0x20U
#define SPI_SR_OVR 0x40U
#define SPI_SR_BSY 0x80U
#define SPI_DR_DR 0xFFFFU
#define SPI_CRCPR_CRCPOLY 0xFFFFU
#define SPI_RXCRCR_RXCRC 0xFFFFU
#define SPI_TXCRCR_TXCRC 0xFFFFU
#define SPI_I2SCFGR_CHLEN 0x0001U
#define SPI_I2SCFGR_DATLEN 0x0006U
#define SPI_I2SCFGR_DATLEN_0 0x0002U
#define SPI_I2SCFGR_DATLEN_1 0x0004U
#define SPI_I2SCFGR_CKPOL 0x0008U
#define SPI_I2SCFGR_I2SSTD 0x0030U
#define SPI_I2SCFGR_I2SSTD_0 0x0010U
#define SPI_I2SCFGR_I2SSTD_1 0x0020U
#define SPI_I2SCFGR_PCMSYNC 0x0080U
#define SPI_I2SCFGR_I2SCFG 0x0300U
#define SPI_I2SCFGR_I2SCFG_0 0x0100U
#define SPI_I2SCFGR_I2SCFG_1 0x0200U
#define SPI_I2SCFGR_I2SE 0x0400U
#define SPI_I2SCFGR_I2SMOD 0x0800U
#define SPI_I2SPR_I2SDIV 0x00FFU
#define SPI_I2SPR_ODD 0x0100U
#define SPI_I2SPR_MCKOE 0x0200U
#define USART_SR_PE 0x0001U
#define USART_SR_FE 0x0002U
#define USART_SR_NE 0x0004U
#define USART_SR_ORE 0x0008U
#define USART_SR_IDLE 0x0010U
#define USART_SR_RXNE 0x0020U
#define USART_SR_TC 0x0040U
#define USART_SR_TXE 0x0080U
#define USART_SR_LBD 0x0100U
#define USART_SR_CTS 0x0200U
#define USART_DR_DR 0x01FFU
#define USART_BRR_DIV_Fraction 0x000FU
#define USART_BRR_DIV_Mantissa 0xFFF0U
#define USART_CR1_SBK 0x0001U
#define USART_CR1_RWU 0x0002U
#define USART_CR1_RE 0x0004U
#define USART_CR1_TE 0x0008U
#define USART_CR1_IDLEIE 0x0010U
#define USART_CR1_RXNEIE 0x0020U
#define USART_CR1_TCIE 0x0040U
#define USART_CR1_TXEIE 0x0080U
#define USART_CR1_PEIE 0x0100U
#define USART_CR1_PS 0x0200U
#define USART_CR1_PCE 0x0400U
#define USART_CR1_WAKE 0x0800U
#define USART_CR1_M 0x1000U
#define USART_CR1_UE 0x2000U
#define USART_CR1_OVER8 0x8000U
#define USART_CR2_ADD 0x000FU
#define USART_CR2_LBDL 0x0020U
#define USART_CR2_LBDIE 0x0040U
#define USART_CR2_LBCL 0x0100U
#define USART_CR2_CPHA 0x0200U
#define USART_CR2_CPOL 0x0400U
#define USART_CR2_CLKEN 0x0800U
#define USART_CR2_STOP 0x3000U
#define USART_CR2_STOP_0 0x1000U
#define USART_CR2_STOP_1 0x2000U
#define USART_CR2_LINEN 0x4000U
#define USART_CR3_EIE 0x0001U
#define USART_CR3_IREN 0x0002U
#define USART_CR3_IRLP 0x0004U
#define USART_CR3_HDSEL 0x0008U
#define USART_CR3_NACK 0x0010U
#define USART_CR3_SCEN 0x0020U
#define USART_CR3_DMAR 0x0040U
#define USART_CR3_DMAT 0x0080U
#define USART_CR3_RTSE 0x0100U
#define USART_CR3_CTSE 0x0200U
#define USART_CR3_CTSIE 0x0400U
#define USART_CR3_ONEBIT 0x0800U
#define USART_GTPR_PSC 0x00FFU
#define USART_GTPR_PSC_0 0x0001U
#define USART_GTPR_PSC_1 0x0002U
#define USART_GTPR_PSC_2 0x0004U
#define USART_GTPR_PSC_3 0x0008U
#define USART_GTPR_PSC_4 0x0010U
#define USART_GTPR_PSC_5 0x0020U
#define USART_GTPR_PSC_6 0x0040U
#define USART_GTPR_PSC_7 0x0080U
#define USART_GTPR_GT 0xFF00U

extern SPI_TypeDef spi1;
#define SPI1 (&spi1)
#define GPIO_Pin_4 16U
#define GPIO_Pin_5 32U
#define GPIO_Pin_6 64U
#define GPIO_Pin_7 128U
#define GPIO_Speed_50MHz 3U
#define RCC_APB2Periph_SPI1 4096U
#define GPIO_PinSource4 4U
#define EXTI_Line4 16U
#define EXTI4_IRQn 10U
#define SPI1_IRQn 11U
#define DMA1_Channel2 (&channels[2])
#define DMA1_Channel3 (&channels[3])
#define DMA1_Channel2_IRQn 2U
#define DMA1_Channel3_IRQn 3U
static inline void __DSB(void) {}

#endif
