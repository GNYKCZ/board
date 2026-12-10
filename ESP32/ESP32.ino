#include <Arduino.h>
#include "RadioProbe.h"
#include "SpiEcho.h"
#include "driver/gpio.h"
#include "driver/spi_slave.h"
#include "esp_attr.h"

#if !CONFIG_IDF_TARGET_ESP32S3
#error Select the ESP32S3 Dev Module board
#endif

namespace {
constexpr gpio_num_t Ready = GPIO_NUM_4;
DMA_ATTR uint8_t spiRx[SPI_DMA_BYTES];
DMA_ATTR uint8_t spiTx[SPI_DMA_BYTES];

void spiArmed(spi_slave_transaction_t *) { gpio_set_level(Ready, 1); }
void spiFinished(spi_slave_transaction_t *) { gpio_set_level(Ready, 0); }

void spiEcho(void *) {
  spi_slave_transaction_t transfer = {};
  transfer.length = SPI_DMA_BYTES * 8;
  uint8_t *tx = spiTx, *rx = spiRx;
  for (;;) {
    transfer.tx_buffer = tx;
    transfer.rx_buffer = rx;
    const esp_err_t result = spi_slave_transmit(SPI2_HOST, &transfer, portMAX_DELAY);
    if (result != ESP_OK) {
      gpio_set_level(Ready, 0);
      RadioBridgeSpiFailed();
      Serial.printf("SPI stopped: %s\n", esp_err_to_name(result));
      vTaskDelete(nullptr);
      return;
    }
    if (!RadioBridgeSpi(tx,rx,transfer.trans_len)) {
      if (transfer.trans_len > SPI_ECHO_BYTES * 8U) memset(rx + SPI_ECHO_BYTES, 0, 4);
      SpiEchoRotate(&tx, &rx, transfer.trans_len);
    }
  }
}

bool startSpi() {
  if (gpio_reset_pin(Ready) != ESP_OK || gpio_set_level(Ready, 0) != ESP_OK ||
      gpio_set_direction(Ready, GPIO_MODE_OUTPUT) != ESP_OK) {
    return false;
  }
  spi_bus_config_t bus = {};
  bus.sclk_io_num = GPIO_NUM_12;
  bus.mosi_io_num = GPIO_NUM_11;
  bus.miso_io_num = GPIO_NUM_13;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.data4_io_num = bus.data5_io_num = bus.data6_io_num = bus.data7_io_num = -1;
  bus.max_transfer_sz = SPI_DMA_BYTES;
  spi_slave_interface_config_t slave = {};
  slave.spics_io_num = GPIO_NUM_10;
  slave.mode = 0;
  slave.queue_size = 1;
  slave.post_setup_cb = spiArmed;
  slave.post_trans_cb = spiFinished;
  if (spi_slave_initialize(SPI2_HOST, &bus, &slave, SPI_DMA_CH_AUTO) != ESP_OK) {
    return false;
  }
  gpio_pullup_en(GPIO_NUM_10);
  if (xTaskCreate(spiEcho, "spi-echo", 3072, nullptr, 4, nullptr) != pdPASS) {
    spi_slave_free(SPI2_HOST);
    return false;
  }
  return true;
}
}

void setup() {
  Serial.begin(115200);
  const bool spiReady = startSpi();
  if (!spiReady) RadioBridgeSpiFailed();
  RadioProbeBegin();
  Serial.printf("SPI echo: %s\n", spiReady ? "started" : "failed");
}

void loop() {
  RadioProbePoll();
}
