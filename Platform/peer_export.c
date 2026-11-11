#include "peer_export.h"
#include "board.h"
#include "test_records.h"
#include "wire.h"
#include <string.h>
static uint8_t header[13];
static unsigned position;
static uint16_t crc;
void PeerExport_Init(void)
{
    GPIO_InitTypeDef pin;
    USART_InitTypeDef uart;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1,ENABLE);
    GPIO_StructInit(&pin); pin.GPIO_Speed=GPIO_Speed_10MHz;
    pin.GPIO_Pin=GPIO_Pin_9; pin.GPIO_Mode=GPIO_Mode_AF_PP; GPIO_Init(GPIOA,&pin);
    pin.GPIO_Pin=GPIO_Pin_10; pin.GPIO_Mode=GPIO_Mode_IPU; GPIO_Init(GPIOA,&pin);
    USART_DeInit(USART1); USART_StructInit(&uart);
    uart.USART_BaudRate=115200U; USART_Init(USART1,&uart); USART_Cmd(USART1,ENABLE);
    memcpy(header,"P2DUMP01",8U); header[8]=BOARD_ROLE_P1?1U:2U;
    header[9]=header[10]=0U; header[11]=(uint8_t)(TEST_RECORD_IMAGE_BYTES>>8);
    header[12]=(uint8_t)TEST_RECORD_IMAGE_BYTES;
    test_records_seal(&g_test_records);
    crc=wire_crc16_ccitt_false(g_test_records.bytes,TEST_RECORD_IMAGE_BYTES);
    position=0U;
}
void PeerExport_Poll(void)
{
    uint32_t status=USART1->SR;
    if (status & (USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE)) {
        uint8_t command=(uint8_t)USART1->DR;
        if (!(status & (USART_SR_ORE|USART_SR_FE|USART_SR_NE)) && command=='D' && !position) { position=1U; }
    }
    if (position && (USART1->SR & USART_SR_TXE)) {
        unsigned index=position-1U;
        uint8_t byte;
        if (index<sizeof(header)) { byte=header[index]; }
        else if (index<sizeof(header)+TEST_RECORD_IMAGE_BYTES) { byte=g_test_records.bytes[index-sizeof(header)]; }
        else { byte=index==sizeof(header)+TEST_RECORD_IMAGE_BYTES?(uint8_t)(crc>>8):(uint8_t)crc; }
        USART1->DR=byte;
        if (++position==sizeof(header)+TEST_RECORD_IMAGE_BYTES+3U) { position=0U; }
    }
}
