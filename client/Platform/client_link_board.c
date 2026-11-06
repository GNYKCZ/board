#include "client_link.h"
#include "stm32f10x.h"

int client_link_init(uint32_t i2c_hz)
{
    GPIO_InitTypeDef pins;
    USART_InitTypeDef uart;
    I2C_InitTypeDef i2c;
    RCC_ClocksTypeDef clocks;
    const IRQn_Type irqs[] = { DMA1_Channel2_IRQn, DMA1_Channel3_IRQn, DMA1_Channel6_IRQn,
                             DMA1_Channel7_IRQn, USART3_IRQn, I2C1_EV_IRQn, I2C1_ER_IRQn };
    unsigned i;
    uint32_t mask;
    RCC_GetClocksFreq(&clocks);
    if (clocks.PCLK1_Frequency != 36000000U || (i2c_hz != 100000U && i2c_hz != 300000U)) {
        return -1;
    }
    mask = __get_PRIMASK();
    __disable_irq();
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3 | RCC_APB1Periph_I2C1, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    /* SWJ_CFG readback is undefined. Preserve other remaps and write SWD explicitly. */
    AFIO->MAPR = (AFIO->MAPR & ~(uint32_t)(AFIO_MAPR_SWJ_CFG | AFIO_MAPR_USART3_REMAP)) |
                 AFIO_MAPR_SWJ_CFG_JTAGDISABLE | AFIO_MAPR_I2C1_REMAP;
    GPIO_StructInit(&pins);
    pins.GPIO_Speed = GPIO_Speed_10MHz;
    pins.GPIO_Pin = GPIO_Pin_10;
    pins.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &pins);
    pins.GPIO_Pin = GPIO_Pin_11;
    pins.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &pins);
    pins.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    pins.GPIO_Mode = GPIO_Mode_AF_OD;
    GPIO_Init(GPIOB, &pins);

    USART_DeInit(USART3);
    USART_StructInit(&uart);
    uart.USART_BaudRate = 115200U;
    USART_Init(USART3, &uart);
    I2C_DeInit(I2C1);
    I2C_StructInit(&i2c);
    i2c.I2C_ClockSpeed = i2c_hz;
    i2c.I2C_DutyCycle = I2C_DutyCycle_2;
    I2C_Init(I2C1, &i2c);
    if ((I2C1->CR2 & I2C_CR2_FREQ) != 36U ||
        I2C1->CCR != (i2c_hz == 300000U ? (I2C_CCR_FS | 40U) : 180U) ||
        I2C1->TRISE != (i2c_hz == 300000U ? 11U : 37U)) {
        I2C_Cmd(I2C1, DISABLE);
        __set_PRIMASK(mask);
        return -1;
    }
    I2C_Cmd(I2C1, ENABLE);
    client_link_enable();
    for (i = 0U; i < sizeof(irqs) / sizeof(irqs[0]); ++i) {
        /* Same priority, so transport IRQs cannot interrupt each other's state changes. */
        NVIC_ClearPendingIRQ(irqs[i]);
        NVIC_SetPriority(irqs[i], 2U);
        NVIC_EnableIRQ(irqs[i]);
    }
    __set_PRIMASK(mask);
    return 0;
}
