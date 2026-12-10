#ifndef BRIDGE_REGISTER_MODEL_H
#define BRIDGE_REGISTER_MODEL_H

extern GPIO_TypeDef bridge_gpio_a, bridge_gpio_b;
extern RCC_TypeDef bridge_rcc;
extern AFIO_TypeDef bridge_afio;
extern EXTI_TypeDef bridge_exti;
extern SPI_TypeDef bridge_spi_1, bridge_spi_2;
extern DMA_TypeDef bridge_dma;
extern DMA_Channel_TypeDef bridge_dma_2, bridge_dma_3, bridge_dma_4, bridge_dma_5;
#if BRIDGE_FAST
extern unsigned bridge_disabled_irq;
#define NVIC_DisableIRQ(irq) (bridge_disabled_irq=(unsigned)(irq))
#endif

#undef GPIOA
#undef GPIOB
#undef RCC
#undef AFIO
#undef EXTI
#undef SPI1
#undef SPI2
#undef DMA1
#undef DMA1_Channel2
#undef DMA1_Channel3
#undef DMA1_Channel4
#undef DMA1_Channel5
#define GPIOA (&bridge_gpio_a)
#define GPIOB (&bridge_gpio_b)
#define RCC (&bridge_rcc)
#define AFIO (&bridge_afio)
#define EXTI (&bridge_exti)
#define SPI1 (&bridge_spi_1)
#define SPI2 (&bridge_spi_2)
#define DMA1 (&bridge_dma)
#define DMA1_Channel2 (&bridge_dma_2)
#define DMA1_Channel3 (&bridge_dma_3)
#define DMA1_Channel4 (&bridge_dma_4)
#define DMA1_Channel5 (&bridge_dma_5)

#endif
