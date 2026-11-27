#include "peer_export.h"
#include "peer_service.h"
#include "board.h"
#include "test_records.h"
#include "wire.h"
#include "../Common/inventory_trace.h"
#include <string.h>
static uint8_t header[13];
static unsigned position;
static uint16_t crc;
static const uint8_t *payload;
static unsigned payload_length;
static void select_payload(const char *magic, const void *data, unsigned size)
{
    memcpy(header,magic,8U); header[8]=BOARD_ROLE_P1?1U:2U;
    header[9]=header[10]=0U; header[11]=(uint8_t)(size>>8); header[12]=(uint8_t)size;
    payload=data; payload_length=size;
    crc=wire_crc16_ccitt_false(payload,payload_length);
}
static void enable_uart(void)
{
    GPIO_InitTypeDef pin;
    USART_InitTypeDef uart;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1,ENABLE);
    GPIO_StructInit(&pin); pin.GPIO_Speed=GPIO_Speed_10MHz;
    pin.GPIO_Pin=GPIO_Pin_9; pin.GPIO_Mode=GPIO_Mode_AF_PP; GPIO_Init(GPIOA,&pin);
    pin.GPIO_Pin=GPIO_Pin_10; pin.GPIO_Mode=GPIO_Mode_IPU; GPIO_Init(GPIOA,&pin);
    USART_DeInit(USART1); USART_StructInit(&uart);
    uart.USART_BaudRate=115200U; USART_Init(USART1,&uart); USART_Cmd(USART1,ENABLE);
}
#if LIVE52_INVENTORY_TRACE
void PeerExport_Enable(void) { enable_uart(); }

int PeerExport_InventoryPoll(void)
{
    static char line[INVENTORY_LINE_BYTES];
    static unsigned sent, length;
    if (position) { return 0; }
    if (sent == length) {
        sent = 0U;
        length = InventoryTrace_Line(line);
    }
    if (sent < length && (USART1->SR & USART_SR_TXE)) { USART1->DR = (uint8_t)line[sent++]; }
    return length != 0U;
}
#endif

void PeerExport_Init(void)
{
#if !LIVE52_INVENTORY_TRACE
    enable_uart();
#endif
    test_records_seal(&g_test_records);
    position=0U;
}
void PeerExport_Poll(void)
{
    uint32_t status=USART1->SR;
    if (status & (USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE)) {
        uint8_t command=(uint8_t)USART1->DR;
        if (!(status & (USART_SR_ORE|USART_SR_FE|USART_SR_NE)) && !position) {
            if (command=='D') {
                select_payload("P2DUMP01",g_test_records.bytes,TEST_RECORD_IMAGE_BYTES);
                position=1U;
            }
#if IP570_SCHEDULE_REPLAY
            else if (command=='T') {
                g_peer_schedule.mode=IP570_SCHEDULE_B?'B':'C';
                g_peer_schedule.completed=(uint16_t)g_peer_service.row;
                g_peer_schedule.cache_hits=(uint16_t)g_peer_service.ahead_prefix_hits;
                g_peer_schedule.before_input=(uint16_t)g_peer_service.prefix_before_input;
                g_peer_schedule.after_input=(uint16_t)g_peer_service.prefix_after_input;
                g_peer_schedule.failure=(uint16_t)g_peer_service.failure;
                select_payload("P2SCHED1",&g_peer_schedule,sizeof(g_peer_schedule));
                position=1U;
            }
#endif
        }
    }
    if (position && (USART1->SR & USART_SR_TXE)) {
        unsigned index=position-1U;
        uint8_t byte;
        if (index<sizeof(header)) { byte=header[index]; }
        else if (index<sizeof(header)+payload_length) { byte=payload[index-sizeof(header)]; }
        else { byte=index==sizeof(header)+payload_length?(uint8_t)(crc>>8):(uint8_t)crc; }
        USART1->DR=byte;
        if (++position==sizeof(header)+payload_length+3U) { position=0U; }
    }
}
