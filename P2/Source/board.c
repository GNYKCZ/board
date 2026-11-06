#include "board.h"
#include "peer_board.h"

volatile BoardDiagnostics g_board;
uint8_t g_spi_rx[BOARD_SPI_BUFFER_SIZE], g_spi_tx[BOARD_SPI_BUFFER_SIZE];
uint8_t g_client_rx[BOARD_CLIENT_RX_BUFFER_SIZE], g_client_tx[BOARD_DMA_BUFFER_SIZE];

uint32_t Board_Init(void) { return PeerBoard_Init(); }
uint32_t Board_CheckIdleConfiguration(void) { return PeerBoard_CheckIdle(); }

void Board_Fault(uint32_t exception)
{
    __disable_irq();
    g_board.fault = exception;
    g_board.initialized = 0U;
    PeerBoard_StopHardware();
    for (;;) { }
}

void assert_failed(uint8_t *file, uint32_t line)
{
    g_board.assert_file = (uint32_t)file;
    g_board.assert_line = line;
    Board_Fault(0xA55EU);
}
