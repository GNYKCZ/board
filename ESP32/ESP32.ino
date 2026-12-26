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

#if WIFI_PRELOAD
// Enter only after the SYNC/READY exchange and the first sequenced cell.
// The third pair is separate because the echo path can swap the original pair.
DMA_ATTR uint8_t extraRx[SPI_DMA_BYTES], extraTx[SPI_DMA_BYTES];
static void streamSpi(uint8_t *tx,uint8_t *rx) {
  static spi_slave_transaction_t slots[2];
  for (unsigned i=0;i<2;i++) {
    slots[i].tx_buffer=i?extraTx:tx;
    slots[i].rx_buffer=i?extraRx:rx;
    slots[i].length=SPI_DMA_BYTES*8;
    if (spi_slave_queue_trans(SPI2_HOST,&slots[i],portMAX_DELAY)!=ESP_OK) return;
  }
  for (unsigned i=0;;i^=1U) {
    spi_slave_transaction_t *done=nullptr;
    if (spi_slave_get_trans_result(SPI2_HOST,&done,portMAX_DELAY)!=ESP_OK || done!=&slots[i]) return;
    uint8_t *out=i?extraTx:tx;
    if (!RadioBridgeSpi(out,i?extraRx:rx,done->trans_len)) return;
    if (spi_slave_queue_trans(SPI2_HOST,done,portMAX_DELAY)!=ESP_OK) return;
  }
}
#endif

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
      // Echo is always 64 bytes. Never echo a stale tail from a larger DMA slot.
      memset(rx + SPI_ECHO_BYTES, 0, SPI_DMA_BYTES - SPI_ECHO_BYTES);
      SpiEchoRotate(&tx, &rx, transfer.trans_len);
    }
#if WIFI_PRELOAD
    else if (RadioBridgePreload(extraTx)) {
      streamSpi(tx,rx);
      gpio_set_level(Ready,0);
      RadioBridgeSpiFailed();
      vTaskDelete(nullptr);
      return;
    }
#endif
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
  slave.queue_size = WIFI_PRELOAD?2:1;
  slave.post_setup_cb = spiArmed;
  slave.post_trans_cb = spiFinished;
  if (spi_slave_initialize(SPI2_HOST, &bus, &slave, SPI_DMA_CH_AUTO) != ESP_OK) {
    return false;
  }
  gpio_pullup_en(GPIO_NUM_10);
#if WIFI_IRQ
  if (xTaskCreatePinnedToCore(spiEcho,"spi",8192,nullptr,19,nullptr,1)!=pdPASS) {
#else
  if (xTaskCreate(spiEcho, "spi-echo", 3072, nullptr, 4, nullptr) != pdPASS) {
#endif
    spi_slave_free(SPI2_HOST);
    return false;
  }
  return true;
}
}

#if !IP570_PEER_WIRED
void setup() {
#if ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
  // A disconnected or slow host must not hold up the radio polling task.
  Serial.setTxBufferSize(2048);
  Serial.setTxTimeoutMs(0);
#endif
  Serial.begin(115200);
#if WIFI_AIR_LAB
  gpio_reset_pin(Ready);
  gpio_set_level(Ready,0);
  gpio_set_direction(Ready,GPIO_MODE_OUTPUT);
  const bool spiReady = true;
#else
  const bool spiReady = startSpi();
#endif
  if (!spiReady) RadioBridgeSpiFailed();
  RadioProbeBegin();
#if WIFI_IRQ
  if (!RadioStartTask()) {
    RadioBridgeSpiFailed();
    Serial.println("Radio task initialization failed");
  }
#endif
#if WIFI_AIR_LAB
  Serial.println("ESP-only air lab, SPI disabled");
#else
  Serial.printf("SPI echo: %s\n", spiReady ? "started" : "failed");
#endif
}

void loop() {
  RadioProbePoll();
}
#endif
