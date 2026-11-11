/* Register-level scenarios for the production board driver, compiled for each role. */
#include <assert.h>
#include <string.h>
#include "board_transport.h"
#include "../Common/wire.h"

volatile BoardDiagnostics g_board;
GPIO_TypeDef gpio_a, gpio_b;
DMA_TypeDef dma_one;
DMA_Channel_TypeDef dma_channels[8];
SPI_TypeDef spi_one;
USART_TypeDef usart_one;
I2C_TypeDef i2c_one;
EXTI_TypeDef exti_one;
uint8_t g_spi_rx[1100], g_spi_tx[1100], g_client_rx[124], g_client_tx[80];

static void reset(void)
{
    memset(&gpio_a, 0, sizeof(gpio_a)); memset(&gpio_b, 0, sizeof(gpio_b));
    memset(&dma_one, 0, sizeof(dma_one)); memset(dma_channels, 0, sizeof(dma_channels));
    memset(&spi_one, 0, sizeof(spi_one)); memset(&usart_one, 0, sizeof(usart_one));
    memset(&i2c_one, 0, sizeof(i2c_one)); memset(&exti_one, 0, sizeof(exti_one));
    memset((void *)&g_board, 0, sizeof(g_board));
    gpio_a.IDR = GPIO_Pin_15;
#if BOARD_GATEWAY_LINK
    dma_channels[4].CCR=dma_channels[5].CCR=dma_channels[6].CCR=dma_channels[7].CCR=DMA_CCR1_EN;
#endif
    Transport_Init();
#if BOARD_GATEWAY_LINK
    assert(dma_channels[4].CCR==DMA_CCR1_EN && dma_channels[5].CCR==DMA_CCR1_EN &&
           dma_channels[6].CCR==DMA_CCR1_EN && dma_channels[7].CCR==DMA_CCR1_EN);
#endif
}

int main(void)
{
    reset();
    assert(Transport_SPI_Arm(sizeof(g_spi_tx) + 1U, 10) == -1);
    assert(Transport_SPI_Arm(553, 10) == 0);
    assert(Transport_SPI_Arm(41, 10) == -1);
#if BOARD_ROLE_P1
    Transport_Poll();
    assert(g_transport[TRANSPORT_SPI].state == TRANSPORT_ARMED);
    gpio_b.IDR = GPIO_Pin_0;
    Transport_Poll();
#else
    gpio_a.IDR = 0;
    exti_one.PR = EXTI_Line15;
    Transport_CS_IRQHandler();
#endif
    assert(g_transport[TRANSPORT_SPI].state == TRANSPORT_ACTIVE);
    dma_channels[2].CNDTR = dma_channels[3].CNDTR = 0;
    spi_one.SR = SPI_SR_TXE;
    Transport_Poll();
    assert(g_transport[TRANSPORT_SPI].state == TRANSPORT_ACTIVE);
#if BOARD_ROLE_P1
#if BOARD_GATEWAY_LINK
    assert(exti_one.RTSR & EXTI_Line0);
    exti_one.PR = EXTI_Line0;
    Transport_Ready_IRQHandler(); /* A rising edge alone must not finish this transfer. */
    Transport_Poll();
    assert(g_transport[TRANSPORT_SPI].state == TRANSPORT_ACTIVE);
    gpio_b.IDR = 0U;
#endif
    exti_one.PR = EXTI_Line0;
    Transport_Ready_IRQHandler(); /* READY may already rise for the next slave transaction. */
    gpio_b.IDR = GPIO_Pin_0;
#else
    gpio_a.IDR = GPIO_Pin_15;
    exti_one.PR = EXTI_Line15;
    Transport_CS_IRQHandler();
#endif
    Transport_Poll();
    assert(g_transport[TRANSPORT_SPI].state == TRANSPORT_DONE);
    assert(g_transport[TRANSPORT_SPI].transferred == 553);
    assert(Transport_Release(TRANSPORT_SPI) == 0);
    assert(Transport_SPI_Arm(41, 5) == 0);
    g_board.systick_ms = 5;
    Transport_Poll();
    assert(g_transport[TRANSPORT_SPI].error == TRANSPORT_ERROR_TIMEOUT);
    assert(Transport_Release(TRANSPORT_SPI) == -1);

    reset();
    assert(Transport_SPI_Arm(41, 5) == 0);
    dma_one.ISR = 8U << 4;
    Transport_DMA_IRQHandler(2);
    assert(g_transport[TRANSPORT_SPI].error == TRANSPORT_ERROR_DMA);
    assert(Transport_ClientSend(25, 10) == -1);

#if !BOARD_ROLE_P1
    reset();
    assert(Transport_SPI_Arm(41, 5) == 0);
    gpio_a.IDR = 0; exti_one.PR = EXTI_Line15;
    Transport_CS_IRQHandler();
    gpio_a.IDR = GPIO_Pin_15; exti_one.PR = EXTI_Line15;
    Transport_CS_IRQHandler();
    Transport_Poll();
    assert(g_transport[TRANSPORT_SPI].error == TRANSPORT_ERROR_LENGTH);
#endif

#if BOARD_GATEWAY_LINK
    return 0; /* Business UART2/SPI2 are owned and tested by their separate drivers. */
#else
    reset();
    g_board.systick_ms = 0xfffffffeU;
    assert(Transport_ClientSend(35, 5) == 0);
    g_board.systick_ms = 3;
    Transport_Poll();
    assert(g_transport[TRANSPORT_CLIENT_TX].error == TRANSPORT_ERROR_TIMEOUT);

#if BOARD_ROLE_P1
    reset();
    assert(Transport_ClientReceive(41, 10) == 0);
    assert(Transport_ClientSend(25, 10) == 0);
    dma_channels[5].CNDTR = 0;
    dma_one.ISR = 2U << 16;
    Transport_DMA_IRQHandler(5);
    assert(g_transport[TRANSPORT_CLIENT_RX].state == TRANSPORT_DONE);
    dma_channels[4].CNDTR = 0;
    Transport_DMA_IRQHandler(4);
    assert(g_transport[TRANSPORT_CLIENT_TX].state == TRANSPORT_ACTIVE);
    usart_one.SR = USART_SR_TC;
    Transport_USART_IRQHandler();
    assert(g_transport[TRANSPORT_CLIENT_TX].state == TRANSPORT_DONE);
    usart_one.SR = USART_SR_RXNE;
    Transport_USART_IRQHandler();
    assert(g_transport[TRANSPORT_CLIENT_RX].error == TRANSPORT_ERROR_LENGTH);
    reset();
    assert(Transport_ClientReceive(41, 10) == 0);
    dma_channels[5].CNDTR = 20;
    usart_one.SR = USART_SR_IDLE;
    Transport_USART_IRQHandler();
    assert(g_transport[TRANSPORT_CLIENT_RX].error == TRANSPORT_ERROR_LENGTH);
#else
    reset();
    assert(Transport_ClientReceive(sizeof(g_client_rx), 10) == 0);
    i2c_one.SR1 = I2C_SR1_ADDR;
    Transport_I2C_Event_IRQHandler();
    dma_channels[7].CNDTR = 1;
    i2c_one.SR1 = I2C_SR1_STOPF;
    Transport_I2C_Event_IRQHandler();
    assert(g_transport[TRANSPORT_CLIENT_RX].state == TRANSPORT_DONE);
    assert(g_transport[TRANSPORT_CLIENT_RX].transferred == WIRE_P2_COMPACT_MAX_BYTES);
    assert(Transport_Release(TRANSPORT_CLIENT_RX) == 0);
    assert(Transport_ClientSend(WIRE_P2_COMPACT_RESULT_BYTES, 10) == 0);
    i2c_one.SR1 = I2C_SR1_ADDR | I2C_SR1_BTF; i2c_one.SR2 = I2C_SR2_TRA | I2C_SR2_BUSY;
    Transport_I2C_Event_IRQHandler();
    assert(dma_channels[6].CNDTR == WIRE_P2_COMPACT_RESULT_BYTES - 2U);
    {
        unsigned i;
        for (i = 0; i < 3; ++i) {
            dma_channels[6].CNDTR = 0;
            dma_one.ISR = 2U << 20;
            Transport_DMA_IRQHandler(6);
            if (i < 2) {
                i2c_one.SR1 = I2C_SR1_BTF; Transport_I2C_Event_IRQHandler();
                assert(dma_channels[6].CNDTR == 1);
            }
        }
    }
    i2c_one.SR1 = I2C_SR1_AF;
    Transport_I2C_Error_IRQHandler();
    Transport_Poll();
    assert(g_transport[TRANSPORT_CLIENT_TX].state == TRANSPORT_ACTIVE);
    i2c_one.SR2 = 0;
    Transport_Poll();
    assert(g_transport[TRANSPORT_CLIENT_TX].state == TRANSPORT_DONE);
    assert(g_transport[TRANSPORT_CLIENT_TX].transferred == WIRE_P2_COMPACT_RESULT_BYTES);

    reset();
    assert(Transport_ClientSend(WIRE_P2_COMPACT_RESULT_BYTES, 10) == 0);
    i2c_one.SR1 = I2C_SR1_ADDR; i2c_one.SR2 = I2C_SR2_TRA;
    Transport_I2C_Event_IRQHandler();
    dma_channels[6].CNDTR = 0;
    i2c_one.SR1 = I2C_SR1_AF;
    Transport_I2C_Error_IRQHandler();
    assert(g_transport[TRANSPORT_CLIENT_TX].error == TRANSPORT_ERROR_LENGTH);

    /* A NACK after DMA prefetched the bulk block, or either tail byte, must
     * fail unless the final byte was really the one being clocked. */
    {
        unsigned stage;
        for (stage = 0; stage < 2; ++stage) {
            reset();
            assert(Transport_ClientSend(WIRE_P2_COMPACT_RESULT_BYTES, 10) == 0);
            i2c_one.SR1 = I2C_SR1_ADDR; i2c_one.SR2 = I2C_SR2_TRA;
            Transport_I2C_Event_IRQHandler();
            dma_channels[6].CNDTR = 0;
            dma_one.ISR = 2U << 20; Transport_DMA_IRQHandler(6);
            if (stage == 1) {
                i2c_one.SR1 = I2C_SR1_BTF; Transport_I2C_Event_IRQHandler();
                dma_channels[6].CNDTR = 0;
            }
            i2c_one.SR1 = I2C_SR1_AF; Transport_I2C_Error_IRQHandler();
            assert(g_transport[TRANSPORT_CLIENT_TX].error == TRANSPORT_ERROR_LENGTH);
        }
    }

    reset();
    assert(Transport_ClientReceive(sizeof(g_client_rx), 10) == 0);
    i2c_one.SR1 = I2C_SR1_ADDR;
    Transport_I2C_Event_IRQHandler();
    dma_channels[7].CNDTR = 0;
    dma_one.ISR = 2U << 24;
    Transport_DMA_IRQHandler(7);
    assert(g_transport[TRANSPORT_CLIENT_RX].error == TRANSPORT_ERROR_LENGTH);
#endif
    return 0;
#endif
}
