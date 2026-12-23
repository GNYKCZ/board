#include "peer_board.h"
#include "../Common/runtime_clock.h"
#if BOARD_ROLE_P1
#include "gateway_config.h"
#if BOARD_CLIENT_BAUD != GW_USART2_BAUD
#error P1 and G must use the same USART2 baud rate
#endif
#endif

static void pin(GPIO_TypeDef *port, uint16_t bits, GPIOMode_TypeDef mode)
{
    GPIO_InitTypeDef config;
    GPIO_StructInit(&config);
    config.GPIO_Pin = bits; config.GPIO_Mode = mode; config.GPIO_Speed = GPIO_Speed_10MHz;
    GPIO_Init(port, &config);
}
static void dma(DMA_Channel_TypeDef *channel, uint32_t peripheral, uint8_t *buffer,
                uint16_t length, uint32_t direction)
{
    DMA_InitTypeDef config;
    DMA_DeInit(channel); DMA_StructInit(&config);
    config.DMA_PeripheralBaseAddr = peripheral; config.DMA_MemoryBaseAddr = (uint32_t)buffer;
    config.DMA_DIR = direction; config.DMA_BufferSize = length;
    config.DMA_MemoryInc = DMA_MemoryInc_Enable; config.DMA_Priority = DMA_Priority_High;
    DMA_Init(channel, &config);
}
static unsigned mode(GPIO_TypeDef *port, unsigned number)
{
    return ((number < 8U ? port->CRL : port->CRH) >> ((number & 7U) * 4U)) & 15U;
}
static unsigned valid_dma(DMA_Channel_TypeDef *channel, uint32_t peripheral, uint8_t *buffer,
                          uint16_t count, uint32_t direction)
{
    return channel->CPAR == peripheral && channel->CMAR == (uint32_t)buffer && channel->CNDTR == count &&
           channel->CCR == (DMA_MemoryInc_Enable | DMA_Priority_High | direction);
}
uint16_t PeerBoard_Microseconds(void) { return (uint16_t)TIM2->CNT; }

void PeerBoard_StopHardware(void)
{
    /* A fault can occur before initialization; only touch clocked peripherals. */
    if (RCC->AHBENR & RCC_AHBPeriph_DMA1) {
        DMA1_Channel2->CCR=DMA1_Channel3->CCR=0U;
        DMA1_Channel4->CCR=DMA1_Channel5->CCR=0U;
        DMA1_Channel6->CCR=DMA1_Channel7->CCR=0U;
        DMA1->IFCR=0x0FFFFFF0UL;
    }
    if (RCC->APB2ENR & RCC_APB2Periph_SPI1) { SPI1->CR2=0U; SPI1->CR1 &= ~(uint32_t)SPI_CR1_SPE; }
#if BOARD_ROLE_P1
    if (RCC->APB1ENR & RCC_APB1Periph_USART2) { USART2->CR3=0U; USART2->CR1=0U; }
    if (RCC->APB2ENR & RCC_APB2Periph_GPIOA) { GPIOA->BSRR=GPIO_Pin_15; }
#else
    if (RCC->APB1ENR & RCC_APB1Periph_SPI2) { SPI2->CR2=0U; SPI2->CR1 &= ~(uint32_t)SPI_CR1_SPE; }
    if (RCC->APB2ENR & RCC_APB2Periph_GPIOB) { GPIOB->BRR=GPIO_Pin_0; }
    if (RCC->APB2ENR & RCC_APB2Periph_GPIOA) { GPIOA->BRR=GPIO_Pin_8; }
#endif
}

uint32_t PeerBoard_CheckIdle(void)
{
    RCC_ClocksTypeDef clocks;
    uint32_t errors = 0U;
    RCC_GetClocksFreq(&clocks);
    g_board.hclk_hz = clocks.HCLK_Frequency; g_board.pclk1_hz = clocks.PCLK1_Frequency;
    g_board.pclk2_hz = clocks.PCLK2_Frequency;
    if (clocks.HCLK_Frequency != 72000000U || clocks.PCLK1_Frequency != 36000000U ||
        clocks.PCLK2_Frequency != 72000000U || RCC_GetSYSCLKSource() != 8U ||
        RCC_GetFlagStatus(RCC_FLAG_HSERDY) == RESET) { errors |= BOARD_ERROR_CLOCK; }
    if (!(AFIO->MAPR & AFIO_MAPR_SPI1_REMAP) ||
        (AFIO->MAPR & (AFIO_MAPR_I2C1_REMAP | AFIO_MAPR_USART1_REMAP | AFIO_MAPR_USART2_REMAP))) {
        errors |= BOARD_ERROR_REMAP;
    }
    if (!valid_dma(DMA1_Channel2, (uint32_t)&SPI1->DR, g_spi_rx, sizeof(g_spi_rx), DMA_DIR_PeripheralSRC) ||
        !valid_dma(DMA1_Channel3, (uint32_t)&SPI1->DR, g_spi_tx, sizeof(g_spi_tx), DMA_DIR_PeripheralDST)) {
        errors |= BOARD_ERROR_DMA;
    }
#if BOARD_ROLE_P1
    if (SPI1->CR1 != (SPI_Mode_Master | SPI_NSS_Soft | BOARD_SPI_PRESCALER | SPI_CR1_SSI) ||
        SPI1->CR2 != 0U) { errors |= BOARD_ERROR_SPI; }
    if (mode(GPIOA,15U) != 1U || mode(GPIOB,3U) != 9U || mode(GPIOB,4U) != 4U ||
        mode(GPIOB,5U) != 9U || mode(GPIOB,0U) != 8U ||
        !(GPIOA->ODR & GPIO_Pin_15)) { errors |= BOARD_ERROR_GPIO; }
    if (mode(GPIOA,2U) != 9U || mode(GPIOA,3U) != 8U || !(GPIOA->ODR & GPIO_Pin_3) ||
        USART2->CR1 != (USART_Mode_Rx | USART_Mode_Tx) || USART2->CR2 || USART2->CR3 ||
        USART2->BRR != 36000000U/BOARD_CLIENT_BAUD) { errors |= BOARD_ERROR_CLIENT; }
    if (!valid_dma(DMA1_Channel6, (uint32_t)&USART2->DR, g_client_rx, sizeof(g_client_rx), DMA_DIR_PeripheralSRC) ||
        !valid_dma(DMA1_Channel7, (uint32_t)&USART2->DR, g_client_tx, sizeof(g_client_tx), DMA_DIR_PeripheralDST)) {
        errors |= BOARD_ERROR_DMA;
    }
#else
    if (SPI1->CR1 != SPI_NSS_Hard || SPI1->CR2 != 0U || SPI2->CR1 != SPI_NSS_Hard || SPI2->CR2 != 0U) {
        errors |= BOARD_ERROR_SPI;
    }
    if (mode(GPIOA,15U) != 8U || mode(GPIOB,3U) != (LIVE52_R3_V45 ? 8U : 4U) || mode(GPIOB,4U) != 9U ||
        mode(GPIOB,5U) != 4U || mode(GPIOB,0U) != 1U || (GPIOB->ODR & GPIO_Pin_0) ||
        mode(GPIOB,12U) != 8U || mode(GPIOB,13U) != (LIVE52_R3_V45 ? 8U : 4U) || mode(GPIOB,14U) != 9U ||
        mode(GPIOB,15U) != 4U || mode(GPIOA,8U) != 1U || (GPIOA->ODR & GPIO_Pin_8)) {
        errors |= BOARD_ERROR_GPIO;
    }
    if (!valid_dma(DMA1_Channel4, (uint32_t)&SPI2->DR, g_client_rx, sizeof(g_client_rx), DMA_DIR_PeripheralSRC) ||
        !valid_dma(DMA1_Channel5, (uint32_t)&SPI2->DR, g_client_tx, sizeof(g_client_tx), DMA_DIR_PeripheralDST)) {
        errors |= BOARD_ERROR_DMA;
    }
#endif
    if ((RCC->APB1ENR & (RCC_APB1Periph_I2C1 | RCC_APB1Periph_USART3)) ||
        (RCC->APB2ENR & RCC_APB2Periph_USART1)) { errors |= BOARD_ERROR_CLIENT; }
#if BOARD_OLED_ENABLED
    if (mode(GPIOB,8U) != 1U || mode(GPIOB,9U) != 1U || mode(GPIOA,0U) != 1U ||
        mode(GPIOA,1U) != 1U || (GPIOB->ODR & GPIO_Pin_8) ||
        (GPIOA->ODR & (GPIO_Pin_0 | GPIO_Pin_1)) != (GPIO_Pin_0 | GPIO_Pin_1)) { errors |= BOARD_ERROR_OLED; }
#endif
    if ((SysTick->CTRL & 7U) != 7U || SysTick->LOAD != 71999U ||
        TIM2->PSC != 71U || TIM2->ARR != 65535U || TIM2->DIER != 0U) { errors |= BOARD_ERROR_SYSTICK; }
    return errors;
}

uint32_t PeerBoard_Init(void)
{
    SPI_InitTypeDef spi;
    SystemCoreClockUpdate();
    g_board.initialized = 0U;
    if (SystemCoreClock != 72000000U) { g_board.errors = BOARD_ERROR_CLOCK; return g_board.errors; }
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    RCC->AHBENR |= RCC_AHBENR_FLITFEN;
    SCB->SCR &= ~(SCB_SCR_SLEEPDEEP_Msk | SCB_SCR_SLEEPONEXIT_Msk);
    RuntimeClock_Init();
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                          RCC_APB2Periph_SPI1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SPI1, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    SPI_I2S_DeInit(SPI1); SPI_StructInit(&spi);
#if BOARD_ROLE_P1
    GPIOA->BSRR = GPIO_Pin_15;
    pin(GPIOA,GPIO_Pin_15,GPIO_Mode_Out_PP);
    pin(GPIOB,GPIO_Pin_3 | GPIO_Pin_5,GPIO_Mode_AF_PP);
    pin(GPIOB,GPIO_Pin_4,GPIO_Mode_IN_FLOATING); pin(GPIOB,GPIO_Pin_0,GPIO_Mode_IPD);
    spi.SPI_Mode = SPI_Mode_Master; spi.SPI_NSS = SPI_NSS_Soft;
    spi.SPI_BaudRatePrescaler = BOARD_SPI_PRESCALER;
#else
    GPIOB->BRR = GPIO_Pin_0;
    pin(GPIOB,GPIO_Pin_0,GPIO_Mode_Out_PP); pin(GPIOA,GPIO_Pin_15,GPIO_Mode_IPU);
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
    pin(GPIOB,GPIO_Pin_3,GPIO_Mode_IPD);
    pin(GPIOB,GPIO_Pin_5,GPIO_Mode_IN_FLOATING);
#else
    pin(GPIOB,GPIO_Pin_3 | GPIO_Pin_5,GPIO_Mode_IN_FLOATING);
#endif
    pin(GPIOB,GPIO_Pin_4,GPIO_Mode_AF_PP);
    spi.SPI_Mode = SPI_Mode_Slave; spi.SPI_NSS = SPI_NSS_Hard;
#endif
    SPI_Init(SPI1,&spi);
#if BOARD_ROLE_P1
    SPI_NSSInternalSoftwareConfig(SPI1,SPI_NSSInternalSoft_Set);
#endif
    dma(DMA1_Channel2,(uint32_t)&SPI1->DR,g_spi_rx,sizeof(g_spi_rx),DMA_DIR_PeripheralSRC);
    dma(DMA1_Channel3,(uint32_t)&SPI1->DR,g_spi_tx,sizeof(g_spi_tx),DMA_DIR_PeripheralDST);
#if BOARD_ROLE_P1
    {
        USART_InitTypeDef uart;
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2,ENABLE);
        pin(GPIOA,GPIO_Pin_2,GPIO_Mode_AF_PP); pin(GPIOA,GPIO_Pin_3,GPIO_Mode_IPU);
        USART_DeInit(USART2); USART_StructInit(&uart);
        uart.USART_BaudRate = BOARD_CLIENT_BAUD;
        USART_Init(USART2,&uart);
        dma(DMA1_Channel6,(uint32_t)&USART2->DR,g_client_rx,sizeof(g_client_rx),DMA_DIR_PeripheralSRC);
        dma(DMA1_Channel7,(uint32_t)&USART2->DR,g_client_tx,sizeof(g_client_tx),DMA_DIR_PeripheralDST);
    }
#else
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2,ENABLE);
    GPIOA->BRR = GPIO_Pin_8;
    pin(GPIOA,GPIO_Pin_8,GPIO_Mode_Out_PP);
    pin(GPIOB,GPIO_Pin_12,GPIO_Mode_IPU);
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
    pin(GPIOB,GPIO_Pin_13,GPIO_Mode_IPD);
    pin(GPIOB,GPIO_Pin_15,GPIO_Mode_IN_FLOATING);
#else
    pin(GPIOB,GPIO_Pin_13 | GPIO_Pin_15,GPIO_Mode_IN_FLOATING);
#endif
    pin(GPIOB,GPIO_Pin_14,GPIO_Mode_AF_PP);
    SPI_I2S_DeInit(SPI2); SPI_StructInit(&spi);
    spi.SPI_Mode = SPI_Mode_Slave; spi.SPI_NSS = SPI_NSS_Hard;
    SPI_Init(SPI2,&spi);
    dma(DMA1_Channel4,(uint32_t)&SPI2->DR,g_client_rx,sizeof(g_client_rx),DMA_DIR_PeripheralSRC);
    dma(DMA1_Channel5,(uint32_t)&SPI2->DR,g_client_tx,sizeof(g_client_tx),DMA_DIR_PeripheralDST);
#endif
#if BOARD_OLED_ENABLED
    GPIOB->BRR = GPIO_Pin_8 | GPIO_Pin_9;
    GPIOA->BSRR = GPIO_Pin_0 | GPIO_Pin_1;
    pin(GPIOB,GPIO_Pin_8 | GPIO_Pin_9,GPIO_Mode_Out_PP);
    pin(GPIOA,GPIO_Pin_0 | GPIO_Pin_1,GPIO_Mode_Out_PP);
#endif
    TIM2->CR1 = 0U; TIM2->DIER = 0U; TIM2->PSC = 71U; TIM2->ARR = 65535U;
    TIM2->EGR = TIM_EGR_UG; TIM2->CNT = 0U; TIM2->SR = 0U; TIM2->CR1 = TIM_CR1_CEN;
    if (SysTick_Config(SystemCoreClock/1000U) != 0U) { g_board.errors = BOARD_ERROR_SYSTICK; return g_board.errors; }
    NVIC_SetPriority(SysTick_IRQn,15U);
    g_board.errors = PeerBoard_CheckIdle();
    g_board.initialized = g_board.errors == 0U;
    return g_board.errors;
}
