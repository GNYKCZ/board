#include "driver/gpio.h"
#include "driver/spi_slave.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include <stdint.h>
#include "../../../../ESP32/SpiEcho.h"

#define PROBE_READY GPIO_NUM_4
#define PROBE_BYTES SPI_DMA_BYTES

static DMA_ATTR uint8_t rx[PROBE_BYTES];
static DMA_ATTR uint8_t tx[PROBE_BYTES];

static void prepared(spi_slave_transaction_t *transaction)
{
    (void)transaction;
    gpio_set_level(PROBE_READY, 1);
}

static void completed(spi_slave_transaction_t *transaction)
{
    (void)transaction;
    gpio_set_level(PROBE_READY, 0);
}

void app_main(void)
{
    const spi_bus_config_t bus = {
        .sclk_io_num = GPIO_NUM_12, .mosi_io_num = GPIO_NUM_11, .miso_io_num = GPIO_NUM_13,
        .quadwp_io_num = -1, .quadhd_io_num = -1, .data4_io_num = -1, .data5_io_num = -1,
        .data6_io_num = -1, .data7_io_num = -1, .max_transfer_sz = PROBE_BYTES,
    };
    const spi_slave_interface_config_t slave = {
        .spics_io_num = GPIO_NUM_10, .mode = 0, .queue_size = 1,
        .post_setup_cb = prepared, .post_trans_cb = completed,
    };
    ESP_ERROR_CHECK(gpio_reset_pin(PROBE_READY));
    ESP_ERROR_CHECK(gpio_set_level(PROBE_READY, 0));
    ESP_ERROR_CHECK(gpio_set_direction(PROBE_READY, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_pullup_en(GPIO_NUM_10));
    ESP_ERROR_CHECK(spi_slave_initialize(SPI2_HOST, &bus, &slave, SPI_DMA_CH_AUTO));

    uint8_t *sending = tx, *receiving = rx;
    spi_slave_transaction_t transfer = { .length = PROBE_BYTES*8U };
    for (;;) {
        transfer.tx_buffer = sending;
        transfer.rx_buffer = receiving;
        ESP_ERROR_CHECK(spi_slave_transmit(SPI2_HOST, &transfer, portMAX_DELAY));
        if (transfer.trans_len > SPI_ECHO_BYTES*8U) memset(receiving + SPI_ECHO_BYTES, 0, 4);
        SpiEchoRotate(&sending, &receiving, transfer.trans_len);
    }
}
